"""Check the single-rehearsal updater without hardware."""

import io
import tempfile
import unittest
from contextlib import nullcontext
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock, patch

from robot import servo_flash as updater
from robot import xdrive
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
        for version in (4, 5):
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
            ):
                for data in (image, None):
                    updater.install(data)
                    self.assertTrue(loader.left)
                    self.assertEqual(
                        [c.args[1] for c in send.call_args_list],
                        [b"!\nENTER DFU\n", f"!\nTEST SERVO{version} 32000\n".encode()],
                    )
                    send.reset_mock()
                    saved = Path((root / "last-servo").read_text())
                    self.assertEqual(saved.read_bytes(), image.read_bytes())
                    self.assertTrue((saved.parent / "retained.log").exists())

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
