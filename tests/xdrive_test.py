"""No hardware access. Exercise CDC and DFU transitions with a file-backed STM32."""

import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from robot import rust_build
from robot import xdrive as x
from tests.rust_build_test import raw_image


class Memory:
    def __init__(self):
        self.flash = b"F" * x.FLASH
        self.programmed = False
        self.left = False
        self.damage_at = None
        self.reads = []

    def read(self, path, size, *, leave=False):
        self.reads.append((size, leave))
        self.left = leave
        data = self.flash[:size]
        path.write_bytes(data)
        return data

    def program(self, path):
        self.left = False
        self.programmed = True
        raw = path.read_bytes()[:-16]
        span = 49152 if len(raw) <= 49152 else 65536
        self.flash = raw.ljust(span, b"\xff") + self.flash[span:]
        if self.damage_at is not None:
            i = self.damage_at
            self.flash = (
                self.flash[:i] + bytes([self.flash[i] ^ 1]) + self.flash[i + 1 :]
            )


class XDriveTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        for name in ("USB", "TTY", "BACKUPS", "CONFIG"):
            self.enterContext(patch.object(x, name, self.root / name))
        self.board = x.Board("1-3", "123456789ABC")
        self.loader = Memory()

    def test_binding_and_rules(self):
        usb = x.USB / self.board.port
        usb.mkdir(parents=True)
        x.TTY.mkdir()
        (x.TTY / "ttyACM7").symlink_to(usb / "ttyACM7")
        for k, v in {
            "serial": self.board.serial,
            "idVendor": "0483",
            "idProduct": x.CDC,
            "busnum": "1",
            "devnum": "123",
        }.items():
            (usb / k).write_text(v + "\n")
        (usb / "product").write_text("Unknown application")
        with self.assertRaisesRegex(ValueError, "Unexpected USB application"):
            x.pair("1-3")
        self.assertFalse((x.CONFIG / "board").exists())
        (usb / "product").write_text(x.PRODUCT)
        x.pair("1-3")
        self.assertEqual(x.paired(), self.board)
        self.assertEqual(self.board.node(x.CDC), Path("/dev/ttyACM7"))
        rules = (x.CONFIG / x.RULE).read_text().splitlines()
        self.assertEqual(len(rules), 2)
        for line in rules:
            for value in (
                self.board.port,
                self.board.serial,
                'MODE:="0600"',
                f'OWNER:="{os.getuid()}"',
            ):
                self.assertIn(value, line)
        self.assertIn('ATTRS{idProduct}=="5740"', rules[0])
        self.assertIn('ATTR{idProduct}=="df11"', rules[1])
        (usb / "idProduct").write_text(x.DFU)
        interface = x.USB / "1-3:1.0"
        interface.mkdir()
        (interface / "interface").write_text("wrong layout")
        with self.assertRaises(ValueError):
            self.board.node(x.DFU)
        (interface / "interface").write_text(x.MAP)
        x.pair("1-3")
        self.assertEqual(self.board.node(x.DFU), Path("/dev/bus/usb/001/123"))
        (usb / "serial").write_text("123456789ABD")
        with self.assertRaises(ValueError):
            self.board.node(x.DFU)
        with self.assertRaises(ValueError):
            x.pair("../usb")

    def test_four_sector_flash_preserves_remaining_bytes(self):
        x.BACKUPS.mkdir()
        raw = raw_image() + b"x" * 12000
        x.flash(self.loader, self.root, rust_build.package(raw))
        self.assertEqual(
            self.loader.flash, raw.ljust(65536, b"\xff") + b"F" * (x.FLASH - 65536)
        )

        self.assertEqual(self.loader.reads, [(65536, False), (2048, True)])

    def test_corrupted_padding_stays_in_dfu(self):
        self.loader.damage_at = 49151
        with self.assertRaisesRegex(ValueError, "verification failed"):
            x.flash(self.loader, self.root, rust_build.package(raw_image()))
        self.assertFalse(self.loader.left)

    def test_explicit_backup_only_reads_and_stays_in_dfu(self):
        with (
            patch.object(x, "paired", return_value=self.board),
            patch.object(x.Board, "node") as node,
            patch.object(x, "tool_path"),
            patch.object(x, "Loader", return_value=self.loader),
        ):
            x.backup()
        node.assert_called_once_with(x.DFU)
        self.assertEqual(self.loader.reads, [(x.FLASH, False)])
        self.assertFalse(self.loader.programmed)
        (backup,) = x.BACKUPS.glob("backup-*/flash.bin")
        self.assertEqual(backup.read_bytes(), self.loader.flash)
        self.assertEqual(
            (backup.parent / "SHA256SUMS").read_text(),
            f"{x.digest(self.loader.flash)}  flash.bin\n",
        )

    def test_backup_refuses_running_application(self):
        with (
            patch.object(x, "paired", return_value=self.board),
            patch.object(
                x.Board, "node", side_effect=ValueError("Unexpected USB mode")
            ),
            patch.object(x, "Loader") as loader,
            self.assertRaisesRegex(ValueError, "USB mode"),
        ):
            x.backup()
        loader.assert_not_called()

    def test_short_dfu_upload_is_rejected(self):
        with (
            patch.object(x.Board, "wait"),
            patch.object(x.Loader, "run", return_value="alt=0 " + x.MAP) as run,
        ):
            loader = x.Loader(self.board, "dfu-util")
            path = self.root / "partial"
            path.write_bytes(bytes(2048))
            with self.assertRaisesRegex(ValueError, "Incomplete"):
                loader.read(path, 49152)
            run.assert_called_with("-a", "0", "-s", "0x08000000:49152", "-U", str(path))
