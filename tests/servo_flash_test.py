"""Check the single-rehearsal updater without hardware."""

import io
import subprocess
import tempfile
import unittest
from contextlib import nullcontext, redirect_stdout
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock, patch

from robot import servo_build, xdrive
from robot import servo_flash as updater
from robot.servo_report import Sample
from tests.xdrive_test import Memory, firmware

IDLE = replace(
    Sample.parse(b"SERVO4 0 0 1 0 12 0 0 0 0 0 1563 6300 0 0 0 0 160 180 0 OK"),
    gate_off=True,
    recorder=True,
)


def boot():
    for i in range(1, 81):
        yield replace(IDLE, tick=i * 400)


def check():
    for i in range(1, 36):
        dry = i <= 25
        yield replace(
            IDLE,
            tick=32000 + i * 400,
            state="test" if dry else "idle",
            gate_off=not dry,
            checked=int(not dry),
            ready=int(i == 35),
            run=32000,
        )


class FlashTest(unittest.TestCase):
    def test_install_and_reuse(self):
        for version in (4, 5, 6, 7):
            with self.subTest(version=version):
                self.install_and_reuse(version)

    def install_and_reuse(self, version):
        board = Mock()
        loader = Memory()
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            image = root / "servo.bin"
            image.write_bytes(
                firmware(servo=version, extra=b"TRACE4 READY" if version == 4 else b"")
            )

            def feedback(fd, log):
                if log.name.endswith("retained.log"):
                    return boot()
                return (
                    replace(s, version=version, recorder=version == 4 and s.gate_off)
                    for s in [*boot(), *check()]
                )

            (root / "last-verified").write_text(xdrive.digest(loader.flash))
            with (
                patch.object(xdrive, "paired", return_value=board),
                patch.object(xdrive, "BACKUPS", root),
                patch.object(xdrive, "tool_path"),
                patch.object(xdrive, "serial_port", return_value=nullcontext(42)),
                patch.object(xdrive, "Loader", return_value=loader),
                patch.object(updater.time, "sleep"),
                patch.object(updater, "send_once") as send,
                patch.object(
                    updater,
                    "reports",
                    side_effect=feedback,
                ),
                patch.object(
                    servo_build, "build", return_value=image.read_bytes()
                ) as build,
            ):
                sources = (
                    [{}, {"last": True}]
                    if version == 7
                    else [{"image": image}, {"last": True}]
                )
                for source in sources:
                    with redirect_stdout(io.StringIO()) as output:
                        updater.install(**source)
                    self.assertEqual(
                        output.getvalue().splitlines()[-1],
                        f"FLASH SUCCESSFUL — SERVO{version} installed and verified. "
                        "Controller idle, gates off.",
                    )
                    self.assertTrue(loader.left)
                    self.assertEqual(
                        [c.args[1] for c in send.call_args_list],
                        [b"!\nENTER DFU\n", f"!\nTEST SERVO{version} 32000\n".encode()],
                    )
                    send.reset_mock()
                    saved = Path((root / "last-servo").read_text())
                    self.assertEqual(saved.read_bytes(), image.read_bytes())
                    self.assertTrue((saved.parent / "retained.log").exists())

                self.assertEqual(build.call_count, int(version == 7))
                with (
                    redirect_stdout(io.StringIO()) as output,
                    patch.object(updater, "check", side_effect=ValueError("No idle")),
                    self.assertRaisesRegex(ValueError, "No idle"),
                ):
                    updater.install(last=True)
                self.assertNotIn("FLASH SUCCESSFUL", output.getvalue())

    def test_failed_build_never_falls_back_or_opens_usb(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "last-verified").write_text("0" * 64)
            (root / "last-servo").write_text("previous")
            with (
                patch.object(xdrive, "BACKUPS", root),
                patch.object(xdrive, "paired") as paired,
                patch.object(
                    servo_build,
                    "build",
                    side_effect=subprocess.CalledProcessError(1, "pio"),
                ),
                self.assertRaises(subprocess.CalledProcessError),
            ):
                updater.install()
            paired.assert_not_called()
            self.assertEqual((root / "last-servo").read_text(), "previous")

    def test_only_publish_a_fresh_valid_servo7_image(self):
        with tempfile.TemporaryDirectory() as folder:
            output = Path(folder) / "servo.bin"
            output.write_bytes(b"previous")

            def compile_image(command, *, cwd, env, check):
                self.assertEqual(
                    (cwd / "platformio.ini").read_bytes(),
                    (servo_build.PROJECT / "platformio.ini").read_bytes(),
                )
                self.assertTrue((cwd / "src/main.cpp").is_file())
                self.assertTrue((cwd / "src/supervision.h").is_file())
                self.assertFalse((cwd / "servo.bin").exists())
                self.assertTrue(check)
                self.assertNotIn("upload", command)
                image = cwd / ".pio/build/servo/firmware.bin"
                self.assertFalse(image.exists())
                if result is not None:
                    image.parent.mkdir(parents=True)
                    image.write_bytes(result)

            with (
                patch.object(servo_build, "OUTPUT", output),
                patch.object(servo_build.subprocess, "run", side_effect=compile_image),
            ):
                for result in (
                    None,
                    b"broken",
                    firmware(servo=4),
                    firmware(servo=5),
                    firmware(servo=6),
                    firmware(servo=7, extra=b"TRACE4 READY"),
                ):
                    with self.assertRaises((FileNotFoundError, ValueError)):
                        servo_build.build()
                    self.assertEqual(output.read_bytes(), b"previous")
                result = firmware(servo=7)
                self.assertEqual(servo_build.build(), result)
                self.assertEqual(output.read_bytes(), result)

    def test_require_stationary_off_and_complete_check(self):
        with self.assertRaises(ValueError):
            updater.idle(boot(), installed=True, version=5)
        for bad in [
            {"gate_off": False},
            {"state": "drive"},
            {"rotor": 60},
            {"recorder": False},
            {"bus": 1390},
            {"tick": 800},
        ]:
            samples = list(boot())
            samples[2] = replace(samples[2], **bad)
            with self.assertRaises(ValueError):
                updater.idle(samples, installed=True)
        for bad in [{"run": 123}, {"state": "fault"}, {"tick": 32000}]:
            samples = list(check())
            samples[1] = replace(samples[1], **bad)
            with self.assertRaises(ValueError):
                updater.check(samples, 32000)
        with self.assertRaises(ValueError):
            updater.check(list(check())[:-1], 32000)

    def test_retained_fault_is_logged_before_reset(self):
        raw = (
            b"ADC_HALT reason=DECAY\r\nXDRIVE DFU1 GATE_OFF servo\r\n"
            b"SERVO4 0 5 0 0 12 0 0 123 66 0 1563 6300 0 0 0 0 160 180 0 DECAY\r\n"
        ) * 12
        log = io.BytesIO()
        with (
            patch.object(updater.select, "select", return_value=([42], [], [])),
            patch.object(updater.os, "read", side_effect=[raw[:71], raw[71:]]),
        ):
            s = updater.idle(updater.reports(42, log))
        self.assertEqual(log.getvalue(), raw)
        self.assertEqual(s.q, 123)
        with self.assertRaises(ValueError):
            updater.idle([replace(s, fault="DRIVER")] * 12)
        with self.assertRaises(ValueError):
            updater.idle([s] * 12, installed=True)
