"""Exercise hardware DFU and Rust USB updates against a file-backed Mini."""

import io
import subprocess
import tempfile
import unittest
from contextlib import nullcontext, redirect_stdout
from pathlib import Path
from unittest.mock import patch

from robot import firmware_limits, rust_build, rust_flash, xdrive
from tests.rust_build_test import raw_image
from tests.xdrive_test import Memory


class RustFlashTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.board = xdrive.Board("1-3", "123456789ABC")
        self.loader = Memory()
        self.usb = self.root / self.board.port
        self.usb.mkdir()
        self.pid = self.usb / "idProduct"
        self.pid.write_text(xdrive.CDC)
        self.product = self.usb / "product"
        self.product.write_text(xdrive.PRODUCT)
        self.blob = rust_build.package(raw_image())
        self.sent = []
        self.pending = []
        self.token = b"XDRIVE RUST1 GATE_OFF 00AB12CD\n"
        self.tick = 0
        self.off = 1
        self.fault = 0
        self.read_step = 400
        self.rotor_step = 0
        self.rotor = 16383
        self.bus = 1564
        self.ready = 1
        self.target = 0
        self.checked_after_boot = 0
        self.enterContext(redirect_stdout(io.StringIO()))

        def mock(obj, name, **kw):
            return self.enterContext(patch.object(obj, name, **kw))

        mock(xdrive, "BACKUPS", new=self.root)
        mock(xdrive, "USB", new=self.root)
        mock(xdrive, "paired", return_value=self.board)
        mock(xdrive, "tool_path")
        mock(xdrive, "Loader", return_value=self.loader)
        self.open_port = mock(xdrive, "serial_port", return_value=nullcontext(42))
        mock(rust_flash.time, "sleep")
        mock(rust_flash.select, "select", return_value=([42], [], []))
        self.build = mock(rust_flash, "build", return_value=self.blob)
        mock(rust_flash, "send", side_effect=self.command)

    def command(self, fd, command):
        self.assertEqual(fd, 42)
        self.sent.append(command)
        if command == b"!":
            answer = b"ERR disabled\n"
        elif command == b"PROFILE":
            self.tick += 1000
            crc = firmware_limits.load()["crc"]
            answer = f"RUST off={self.off} ticks={self.tick} fault={self.fault} compute_max=3720 config={crc} design=678\n".encode()
        elif command == b"READ":
            self.tick = (self.tick + self.read_step) % 2**32
            self.rotor = (self.rotor + self.rotor_step) % 16384
            checked = self.checked_after_boot if self.loader.left else 1
            answer = (
                f"RUST1 {self.tick} 0 {self.ready} {checked} {self.rotor} 0 0 0 0 {self.target} "
                f"{self.bus} 5600 0 0 0 0 160 180 0 0 0 0 0 1 0\n"
            ).encode()
        elif command == b"DFU?":
            answer = self.token
        else:
            self.assertEqual(command, b"ENTER DFU 00AB12CD")
            return
        self.pending.extend([answer[:4], answer[4:]])

    def install(self, *, isolated=False, prepared=None):
        with patch.object(
            rust_flash.os, "read", side_effect=lambda fd, n: self.pending.pop(0)
        ):
            rust_flash.install(isolated=isolated, prepared=prepared)

    def test_prepared_update_checks_design_after_boot_without_rebuilding(self):
        self.install(prepared=(self.blob, 678))
        self.build.assert_not_called()
        self.assertEqual(self.loader.flash[: len(self.blob) - 16], self.blob[:-16])

    def test_prepared_update_rejects_wrong_design_after_boot(self):
        with self.assertRaisesRegex(ValueError, "design did not verify"):
            self.install(prepared=(self.blob, 679))
        self.assertEqual(self.sent.count(b"ENTER DFU 00AB12CD"), 1)

    def test_manual_dfu_then_usb_update(self):
        self.pid.write_text(xdrive.DFU)
        self.product.unlink()
        self.fault = 1  # J4 unplugged for hardware boot
        self.install(isolated=True)
        self.open_port.assert_called_once_with(self.board)
        self.assertFalse(any(cmd.startswith(b"ENTER") for cmd in self.sent))
        self.assertEqual(self.loader.flash[: len(self.blob) - 16], self.blob[:-16])

        self.pid.write_text(xdrive.CDC)
        self.product.write_text(xdrive.PRODUCT)
        self.fault = 0
        updated = rust_build.package(raw_image() + b"v2")
        self.build.return_value = updated
        self.install()
        self.assertEqual(self.sent.count(b"ENTER DFU 00AB12CD"), 1)
        self.assertEqual(self.sent.count(b"READ"), 160)
        self.assertEqual(
            set(self.sent), {b"!", b"READ", b"PROFILE", b"DFU?", b"ENTER DFU 00AB12CD"}
        )
        self.assertEqual(len(list(self.root.glob("*/verified.log"))), 2)
        self.assertEqual(self.loader.flash[: len(updated) - 16], updated[:-16])
        self.assertEqual(self.loader.reads, [(49152, False), (2048, True)] * 2)
        self.assertFalse(list(self.root.rglob("*.bin")))
        self.assertFalse((self.root / "last-verified").exists())

    def test_connected_update_refuses_existing_dfu(self):
        self.pid.write_text(xdrive.DFU)
        self.product.unlink()
        with self.assertRaisesRegex(ValueError, "already in DFU.*--isolated"):
            self.install()
        self.open_port.assert_not_called()
        xdrive.Loader.assert_not_called()

    def test_connected_update_requires_live_healthy_standstill_before_reset(self):
        for key, value, message in [
            ("fault", 17, "latched fault"),
            ("target", 1, "zero current demand"),
            ("rotor_step", 1, "Rotor moved"),
            ("bus", 1450, "Unexpected supply"),
            ("read_step", 0, "Stale telemetry"),
            ("ready", 0, "Missing gate-off preflight"),
        ]:
            with self.subTest(key=key), patch.object(self, key, value):
                with self.assertRaisesRegex(ValueError, message):
                    self.install()
                self.assertNotIn(b"DFU?", self.sent)
                self.assertFalse(self.loader.programmed)

    def test_software_update_requires_fresh_idle_after_flash(self):
        self.checked_after_boot = 1
        with self.assertRaisesRegex(ValueError, "fresh boot"):
            self.install()
        self.assertTrue(self.loader.left)
        self.assertEqual(self.sent.count(b"ENTER DFU 00AB12CD"), 1)

    def test_other_application_requires_hardware_dfu(self):
        self.product.write_text("unrelated device")
        with self.assertRaisesRegex(ValueError, "hardware DFU"):
            self.install()
        self.open_port.assert_not_called()
        self.assertFalse(self.loader.programmed)

    def test_reboot_back_to_rust_stops_before_writing(self):
        self.fault = 2
        with (
            patch.object(xdrive, "Loader", side_effect=ValueError("DFU timeout")),
            patch.object(
                xdrive.Board, "node", return_value=Path("/dev/ttyACM1")
            ) as node,
            self.assertRaisesRegex(ValueError, "No flash written.*hardware DFU"),
        ):
            self.install(isolated=True)
        node.assert_called_once_with(xdrive.CDC)
        self.open_port.assert_called_once_with(self.board)
        self.assertEqual(self.sent.count(b"ENTER DFU 00AB12CD"), 1)
        self.assertFalse(self.loader.programmed)
        self.assertFalse(list(self.root.glob("*/verified.log")))

    def test_other_device_after_reset_preserves_original_dfu_error(self):
        with (
            patch.object(xdrive, "Loader", side_effect=ValueError("DFU timeout")),
            patch.object(xdrive.Board, "node", side_effect=ValueError("USB changed")),
            self.assertRaisesRegex(ValueError, "DFU timeout"),
        ):
            self.install()
        self.open_port.assert_called_once_with(self.board)
        self.assertFalse(self.loader.programmed)

    def test_refuse_unsafe_gate_and_bad_tokens(self):
        self.off = 0
        with self.assertRaisesRegex(ValueError, "gate-off profile"):
            self.install()
        self.off = 1
        for self.token in [
            b"ERR disabled\n",
            b"XDRIVE RUST1 GATE_OFF 01\n",
            b"XDRIVE UNKNOWN GATE_OFF 00AB12CD\n",
        ]:
            with self.assertRaisesRegex(ValueError, "token"):
                self.install()
        self.assertFalse(any(cmd.startswith(b"ENTER") for cmd in self.sent))
        self.assertFalse(self.loader.programmed)

    def test_bad_readback_never_reboots_or_marks_verified(self):
        self.loader.damage_at = 0
        with self.assertRaisesRegex(ValueError, "verification failed"):
            self.install()
        self.assertFalse(self.loader.left)
        self.assertFalse(list(self.root.glob("*/verified.log")))
        self.assertEqual(self.open_port.call_count, 1)

    def test_isolated_fault_recovery_still_checks_postflight(self):
        self.fault = 4
        with self.assertRaisesRegex(ValueError, "healthy sampling"):
            self.install(isolated=True)
        self.assertTrue(self.loader.left)
        self.assertIn(b"ENTER DFU 00AB12CD", self.sent)
        self.assertTrue(list(self.root.glob("*/verified.log")))

    def test_bad_build_cannot_open_usb(self):
        self.build.return_value = b"invalid firmware"
        with self.assertRaises(ValueError):
            self.install()
        self.build.side_effect = subprocess.CalledProcessError(1, "cargo")
        with self.assertRaises(subprocess.CalledProcessError):
            self.install()
        self.open_port.assert_not_called()

    def test_board_identity_stays_scoped_to_the_product(self):
        tty = self.root / "tty"
        tty.mkdir()
        (tty / "ttyACM7").symlink_to(self.usb / "ttyACM7")
        for key, value in (
            ("serial", self.board.serial),
            ("idVendor", "0483"),
            ("idProduct", "5740"),
        ):
            (self.usb / key).write_text(value)
        with patch.object(xdrive, "TTY", tty):
            self.product.write_text("unrelated device")
            with self.assertRaises(ValueError):
                self.board.node(xdrive.CDC)
            self.product.write_text(xdrive.PRODUCT)
            self.assertEqual(self.board.node(xdrive.CDC), Path("/dev/ttyACM7"))
            (self.usb / "serial").write_text("000000000000")
            with self.assertRaises(ValueError):
                self.board.node(xdrive.CDC)


class BuildTest(unittest.TestCase):
    def test_build_reuses_a_private_target_directory(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        target = Path(tmp.name) / "cache" / "target"
        output = target / rust_build.TARGET / "release/bench.bin"
        output.parent.mkdir(parents=True)
        output.write_bytes(b"stale")

        def fake_build(args, *, cwd, env, check):
            self.assertEqual(args, ["mise", "run", "firmware-rust"])
            self.assertEqual(env["CARGO_TARGET_DIR"], str(target))
            self.assertTrue(check)
            self.assertFalse(output.exists(), "stale output must be removed first")
            output.write_bytes(b"fresh")

        with patch.object(subprocess, "run", side_effect=fake_build) as run:
            self.assertEqual(rust_flash.build(target), b"fresh")
            self.assertEqual(rust_flash.build(target), b"fresh")
        self.assertEqual(run.call_count, 2)
        self.assertEqual(target.stat().st_mode & 0o777, 0o700)

    def test_failed_build_leaves_no_image(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        target = Path(tmp.name) / "target"
        output = target / rust_build.TARGET / "release/bench.bin"
        output.parent.mkdir(parents=True)
        output.write_bytes(b"stale")
        error = subprocess.CalledProcessError(1, "cargo")
        with (
            patch.object(subprocess, "run", side_effect=error),
            self.assertRaises(subprocess.CalledProcessError),
        ):
            rust_flash.build(target)
        self.assertFalse(output.exists())
