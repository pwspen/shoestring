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
        self.damage = False

    def read(self, path, leave=False):
        self.left = leave
        data = self.flash[:2048] if leave else self.flash
        path.write_bytes(data)
        return data

    def program(self, path):
        assert (path.parent / "before.bin").read_bytes() == self.flash
        self.programmed = True
        raw = path.read_bytes()[:-16]
        span = 49152 if len(raw) <= 49152 else 65536
        self.flash = raw.ljust(span, b"\xff") + self.flash[span:]
        if self.damage:
            self.flash = self.flash[:-1] + b"?"


class XDriveTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        for name in ("USB", "TTY", "BACKUPS", "CONFIG"):
            self.enterContext(patch.object(x, name, self.root / name))
        self.board = x.Board("1-3", "123456789ABC")
        self.loader = Memory()
        self.expected = x.digest(self.loader.flash)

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
        x.flash(self.loader, self.root, self.expected, rust_build.package(raw))
        self.assertEqual(
            self.loader.flash, raw.ljust(65536, b"\xff") + b"F" * (x.FLASH - 65536)
        )

    def test_wrong_or_short_backup_never_writes(self):
        for i, data in enumerate((b"T" * x.FLASH, b"F" * 2048)):
            self.loader.flash = data
            folder = self.root / str(i)
            folder.mkdir()
            with self.assertRaises(ValueError):
                x.flash(
                    self.loader, folder, self.expected, rust_build.package(raw_image())
                )
            self.assertFalse(self.loader.programmed)

    def test_corrupted_tail_stays_in_dfu(self):
        self.loader.damage = True
        with self.assertRaisesRegex(ValueError, "verification failed"):
            x.flash(
                self.loader, self.root, self.expected, rust_build.package(raw_image())
            )
        self.assertFalse(self.loader.left)
        self.assertFalse((x.BACKUPS / "last-verified").exists())
