"""Exercise the USB update round trip against a file-backed Mini."""

import io
import subprocess
import tempfile
import unittest
from contextlib import nullcontext, redirect_stdout
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

from robot import rust_build, rust_flash, servo_build, servo_flash, xdrive
from tests.rust_build_test import raw_image
from tests.xdrive_test import Memory, firmware


class RustFlashTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.board = xdrive.Board("1-3", "123456789ABC")
        self.rust = replace(self.board, product=rust_build.PRODUCT)
        self.loader = Memory()
        self.usb = self.root / self.board.port
        self.usb.mkdir()
        self.product = self.usb / "product"
        self.product.write_text(self.rust.product)
        self.last = self.root / "last-verified"
        self.last.write_text(xdrive.digest(self.loader.flash))
        self.blob = rust_build.package(raw_image())
        self.sent = []
        self.pending = []
        self.token = b"XDRIVE RUST1 GATE_OFF 00AB12CD\n"
        self.tick = 0
        self.off = 1
        self.fault = 0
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
        mock(servo_flash, "send_once", side_effect=self.command)
        self.servo_enter = mock(servo_flash, "enter_dfu")
        self.verify = mock(servo_flash, "verify")

    def command(self, fd, command):
        self.assertEqual(fd, 42)
        self.sent.append(command)
        if command == b"!\n":
            answer = b"ERR disabled\n"
        elif command == b"PROFILE\n":
            self.tick += 1000
            answer = f"REHEARSE off={self.off} ticks={self.tick} late=0 fault={self.fault} synthetic_ma=-20\n".encode()
        elif command == b"DFU?\n":
            answer = self.token
        else:
            self.assertEqual(command, b"ENTER DFU 00AB12CD\n")
            return
        self.pending.extend([answer[:4], answer[4:]])

    def install(self, **options):
        with patch.object(
            rust_flash.os, "read", side_effect=lambda fd, n: self.pending.pop(0)
        ):
            rust_flash.install(**options)

    def test_servo_to_rust_then_usb_update_and_return(self):
        self.product.write_text(self.board.product)
        self.install()
        self.servo_enter.assert_called_once()
        self.assertEqual(self.open_port.call_args.args, (self.rust,))
        self.assertFalse(any(cmd.startswith(b"ENTER") for cmd in self.sent))
        self.assertEqual(self.loader.flash[: len(self.blob) - 16], self.blob[:-16])
        self.assertFalse((self.root / "last-servo").exists())
        self.product.write_text(self.rust.product)
        updated = rust_build.package(raw_image() + b"v2")
        self.build.return_value = updated
        self.install()
        self.assertEqual(self.sent.count(b"ENTER DFU 00AB12CD\n"), 1)
        self.assertEqual(self.last.read_text(), xdrive.digest(self.loader.flash))
        self.assertEqual(self.loader.flash[: len(updated) - 16], updated[:-16])
        self.verify.assert_not_called()
        servo = firmware(servo=7)
        with patch.object(servo_build, "build", return_value=servo):
            self.install(restore=True)
        self.verify.assert_called_once()
        self.assertEqual(self.verify.call_args.args[0], self.board)
        self.assertEqual(self.verify.call_args.args[2], 7)
        self.assertEqual(self.sent.count(b"ENTER DFU 00AB12CD\n"), 2)
        self.assertEqual(
            Path((self.root / "last-servo").read_text()).read_bytes(), servo
        )
        self.assertEqual(len(list(self.root.glob("*/before.bin"))), 3)

    def test_refuse_unsafe_gate_and_bad_tokens(self):
        self.off = 0
        with self.assertRaisesRegex(ValueError, "gate-off profile"):
            self.install()
        self.off = 1
        for self.token in [
            b"ERR disabled\n",
            b"XDRIVE RUST1 GATE_OFF 01\n",
            b"XDRIVE DFU1 GATE_OFF servo\n",
        ]:
            with self.assertRaisesRegex(ValueError, "token"):
                self.install()
        self.assertFalse(any(cmd.startswith(b"ENTER") for cmd in self.sent))
        self.assertFalse(self.loader.programmed)

    def test_bad_readback_never_reboots_or_marks_verified(self):
        self.loader.damage = True
        prior = self.last.read_text()
        with self.assertRaisesRegex(ValueError, "verification failed"):
            self.install()
        self.assertFalse(self.loader.left)
        self.assertEqual(self.last.read_text(), prior)
        self.assertEqual(self.open_port.call_count, 1)

    def test_fault_allows_gate_off_recovery_but_fails_postflight(self):
        self.fault = 4
        with self.assertRaisesRegex(ValueError, "healthy sampling"):
            self.install()
        self.assertTrue(self.loader.left)
        self.assertIn(b"ENTER DFU 00AB12CD\n", self.sent)
        self.assertEqual(self.last.read_text(), xdrive.digest(self.loader.flash))

    def test_bad_build_cannot_open_usb(self):
        self.build.return_value = firmware(servo=7)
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
            with self.assertRaises(ValueError):
                self.board.node(xdrive.CDC)
            self.assertEqual(self.rust.node(xdrive.CDC), Path("/dev/ttyACM7"))
            (self.usb / "serial").write_text("000000000000")
            with self.assertRaises(ValueError):
                self.rust.node(xdrive.CDC)
