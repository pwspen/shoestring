"""No hardware access. Exercise CDC and DFU transitions with a file-backed STM32."""

import os
import struct
import tempfile
import unittest
import zlib
from pathlib import Path
from unittest.mock import patch

from robot import xdrive as x


def firmware(
    offsets=False,
    pulse=False,
    extra=b"",
    *,
    pwm=False,
    align=False,
    polarity=False,
    foc=False,
    servo=False,
):
    mode = (
        b"pwm" if pwm else b"pulse" if pulse else b"offsets" if offsets else b"timing"
    )
    if align:
        mode = b"align"
    if polarity:
        mode = b"polarity"
    if foc:
        mode = b"foc"
    if servo:
        mode = b"servo"
    raw = (
        struct.pack("<II", 0x20020000, 0x08000081)
        + x.MARKER
        + mode
        + b"\0ENTER DFU\0ADC_RUN n="
    )
    if offsets:
        raw += b"PHASES DISCONNECTED MEASURE OFFSETS\0ADC_OFFSET state="
    if pulse:
        raw += b"CHECK TIMER B\0CHECK TIMER C\0ONE PULSE A TO B\0ONE PULSE A TO C\0"
    if pwm:
        raw += b"CHECK PWM GATE OFF\0ONE PWM A TO B UNLOADED SECURED\0PWM next=\0PWM_ZERO\0"
    if align:
        raw += b"CHECK ALIGN GATE OFF\0ONE ALIGN BRAKE UNLOADED SECURED\0ALIGN next=\0ALIGN_ROW \0ALIGN_ZERO\0"
    if polarity:
        raw += b"CHECK POLARITY GATE OFF\0ONE POLARITY A TO BC UNLOADED SECURED\0"
        raw += b"POLARITY next=\0POLARITY_ZERO\0POLARITY_MOTION\0"
    if foc:
        raw += b"CHECK FOC GATE OFF\0ONE FOC POSITIVE UNLOADED SECURED\0"
        raw += b"ONE FOC NEGATIVE UNLOADED SECURED\0FOC next=\0FOC_ZERO\0FOC_MOTION\0"
    if servo:
        tag = f"SERVO{2 if servo is True else servo} ".encode()
        raw += (
            b"TEST "
            + tag
            + b"\0RUN "
            + tag
            + b"\0KEEP \0STOP\0"
            + tag
            + b"\0FEEDBACK_LOST"
        )
    raw += extra
    data = raw.ljust(35000, b"\xff") + bytes.fromhex("ffff11df8304000155464410")
    return data + struct.pack("<I", zlib.crc32(data) ^ 0xFFFFFFFF)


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
        self.flash = raw.ljust(x.SECTORS, b"\xff") + self.flash[x.SECTORS :]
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
        self.image = self.root / "timing.bin"
        self.image.write_bytes(firmware())

    def test_binding_and_rules(self):
        usb = x.USB / self.board.port
        usb.mkdir(parents=True)
        x.TTY.mkdir()
        (x.TTY / "ttyACM7").symlink_to(usb / "ttyACM7")
        for k, v in {
            "serial": self.board.serial,
            "idVendor": "0483",
            "idProduct": x.CDC,
            "product": "GENERIC_F405RGTX CDC in FS Mode",
            "busnum": "1",
            "devnum": "123",
        }.items():
            (usb / k).write_text(v + "\n")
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
        self.assertEqual(self.board.node(x.DFU), Path("/dev/bus/usb/001/123"))
        (usb / "serial").write_text("123456789ABD")
        with self.assertRaises(ValueError):
            self.board.node(x.DFU)
        with self.assertRaises(ValueError):
            x.pair("../usb")

    def test_image_checks(self):
        good = firmware()
        self.assertEqual(x.validate(good), b"timing")
        self.assertEqual(x.validate(firmware(True), True), b"offsets")
        for bad in (b"", good[:-16], good[:-1] + bytes([good[-1] ^ 1]), firmware(True)):
            with self.assertRaises(ValueError):
                x.validate(bad)
        with self.assertRaises(ValueError):
            x.validate(good, True)
        with self.assertRaises(ValueError):
            x.validate(good[:9] + b"\x00" + good[10:])

    def test_pulse_is_explicit_and_cannot_bootstrap(self):
        blob = firmware(pulse=True)
        self.assertEqual(x.validate(blob, pulse=True), b"pulse")
        for options in ({}, {"offsets": True}, {"offsets": True, "pulse": True}):
            with self.assertRaises(ValueError):
                x.validate(blob, **options)
        for bad in (
            firmware(),
            firmware(True),
            firmware(pulse=True, extra=x.MARKER + b"timing\0"),
        ):
            with self.assertRaises(ValueError):
                x.validate(bad, pulse=True)
        with self.assertRaises(ValueError):
            x.validate(firmware(extra=b"ONE PULSE A TO B"))
        self.image.write_bytes(blob)
        with self.assertRaisesRegex(ValueError, "Bootstrap"):
            x.update(self.board, self.image, True, False, self.expected, pulse=True)

    def test_pwm_is_explicit_and_cannot_bootstrap(self):
        blob = firmware(pwm=True)
        self.assertEqual(x.validate(blob, pwm=True), b"pwm")
        for options in (
            {},
            {"pulse": True},
            {"offsets": True},
            {"pwm": True, "pulse": True},
        ):
            with self.assertRaises(ValueError):
                x.validate(blob, **options)
        for bad in (
            firmware(pulse=True),
            firmware(pwm=True, extra=b"ONE PULSE A TO B"),
            firmware(pwm=True, extra=x.MARKER + b"timing\0"),
        ):
            with self.assertRaises(ValueError):
                x.validate(bad, pwm=True)
        with self.assertRaises(ValueError):
            x.validate(firmware(extra=b"ONE PWM A TO B UNLOADED SECURED"))
        self.image.write_bytes(blob)
        with self.assertRaisesRegex(ValueError, "Bootstrap"):
            x.update(self.board, self.image, True, False, self.expected, pwm=True)

    def test_alignment_is_explicit_and_excludes_drive(self):
        blob = firmware(align=True)
        self.assertEqual(x.validate(blob, align=True), b"align")
        for options in ({}, {"pwm": True}, {"align": True, "pulse": True}):
            with self.assertRaises(ValueError):
                x.validate(blob, **options)
        with self.assertRaises(ValueError):
            x.validate(firmware(align=True, pwm=True), align=True)
        with self.assertRaises(ValueError):
            x.validate(firmware(extra=b"ONE ALIGN BRAKE UNLOADED SECURED"))
        self.image.write_bytes(blob)
        with self.assertRaisesRegex(ValueError, "Bootstrap"):
            x.update(self.board, self.image, True, False, self.expected, align=True)

    def test_polarity_image_is_exclusive(self):
        blob = firmware(polarity=True)
        self.assertEqual(x.validate(blob, polarity=True), b"polarity")
        for options in ({}, {"align": True}, {"polarity": True, "pwm": True}):
            with self.assertRaises(ValueError):
                x.validate(blob, **options)
        for other in ("align", "pwm", "pulse", "offsets"):
            with self.assertRaises(ValueError):
                x.validate(firmware(polarity=True, **{other: True}), polarity=True)
        with self.assertRaises(ValueError):
            x.validate(firmware(extra=b"ONE POLARITY A TO BC UNLOADED SECURED"))
        self.image.write_bytes(blob)
        with self.assertRaisesRegex(ValueError, "Bootstrap"):
            x.update(self.board, self.image, True, False, self.expected, polarity=True)

    def test_servo_requires_explicit_selection_and_all_capabilities(self):
        blob = firmware(servo=True)
        self.assertEqual(x.validate(blob, servo=True), b"servo")
        self.assertEqual(x.validate(firmware(servo=3), servo=True), b"servo")
        self.assertEqual(x.validate(firmware(servo=4), servo=True), b"servo")
        self.assertEqual(x.validate(firmware(servo=5), servo=True), b"servo")
        self.assertEqual(x.validate(firmware(servo=6), servo=True), b"servo")
        for extra in (
            b"TEST SERVO6 ",
            b"RUN SERVO6 ",
            b"TEST SERVO3 ",
            b"RUN SERVO3 ",
            b"RUN SERVO5 ",
            b"TEST SERVO5 ",
        ):
            with self.assertRaises(ValueError):
                x.validate(firmware(servo=4, extra=extra), servo=True)
        for extra in (b"TEST SERVO2 ", b"RUN SERVO2 "):
            with self.assertRaises(ValueError):
                x.validate(firmware(servo=3, extra=extra), servo=True)
        for opts in ({}, {"foc": True}, {"foc": True, "servo": True}):
            with self.assertRaises(ValueError):
                x.validate(blob, **opts)
        for old in (b"RUN SERVO ", b"RUN CONTINUOUS ", b"SERVO1 "):
            with self.assertRaisesRegex(ValueError, "legacy"):
                x.validate(firmware(servo=True, extra=old), servo=True)
        for token in x.CAPABILITIES[b"servo"]:
            with self.assertRaises(ValueError):
                x.validate(firmware(extra=token))
        with self.assertRaises(ValueError):
            x.validate(firmware(foc=True), servo=True)
        with self.assertRaises(ValueError):
            x.update(self.board, self.image, True, False, self.expected, servo=True)

    def test_foc_image_requires_both_signs_and_explicit_selection(self):
        blob = firmware(foc=True)
        self.assertEqual(x.validate(blob, foc=True), b"foc")
        with self.assertRaises(ValueError):
            x.validate(blob)
        for other in ("polarity", "align", "pwm", "pulse", "offsets"):
            flag = {other: True}
            with self.assertRaises(ValueError):
                x.validate(blob, **flag)
            with self.assertRaises(ValueError):
                x.validate(blob, foc=True, **flag)
            with self.assertRaises(ValueError):
                x.validate(firmware(foc=True, **flag), foc=True)
        for sign in (b"POSITIVE", b"NEGATIVE"):
            token = b"ONE FOC " + sign + b" UNLOADED SECURED"
            with self.assertRaises(ValueError):
                x.validate(firmware(extra=token))
            partial = blob[:-4].replace(token, b"_" * len(token))
            with self.assertRaisesRegex(ValueError, "capability"):
                x.validate(
                    partial + struct.pack("<I", zlib.crc32(partial) ^ 0xFFFFFFFF),
                    foc=True,
                )
        self.image.write_bytes(blob)
        with self.assertRaisesRegex(ValueError, "Bootstrap"):
            x.update(self.board, self.image, True, False, self.expected, foc=True)

    def test_powered_image_handshakes_do_not_arm(self):
        self.enterContext(patch.object(x, "serial_port"))
        self.enterContext(patch.object(x.select, "select", return_value=([91], [], [])))
        write = self.enterContext(patch.object(os, "write"))
        for kind in (b"pulse", b"pwm", b"align", b"polarity", b"foc", b"servo"):
            lines = [
                x.MARKER + kind + b"\n",
                b"GATE_OFF frame=0xAC7018 status=OK deg=242.49\n",
            ]
            with patch.object(os, "read", side_effect=lines):
                x.handshake(self.board, kind)
        write.assert_not_called()

    def test_flash_and_return(self):
        # Feed fragmented CDC data before and after the emulated flash.
        self.enterContext(patch.object(x, "tool_path", return_value="dfu-util"))
        self.enterContext(patch.object(x, "Loader", return_value=self.loader))
        self.enterContext(
            patch.object(x, "serial_port")
        ).return_value.__enter__.return_value = 91
        self.enterContext(patch.object(x.select, "select", return_value=([91], [], [])))
        self.enterContext(patch.object(x.time, "sleep"))
        self.enterContext(
            patch.object(
                os,
                "read",
                side_effect=[
                    b"GATE_OFF frame=0x0 status=OK deg=0.00\n",
                    x.MARKER,
                    b"timing\r\n",
                    x.MARKER + b"timing\r\n",
                    b"GATE_OFF frame=0x0 status=OK deg=0.00\n",
                ],
            )
        )
        command = b"!\nENTER DFU\n"
        write = self.enterContext(patch.object(os, "write", return_value=len(command)))
        x.update(self.board, self.image, False, False, self.expected)
        write.assert_called_once_with(91, command)
        self.assertTrue(self.loader.left)
        self.assertEqual(
            (x.BACKUPS / "last-verified").read_text(), x.digest(self.loader.flash)
        )
        self.assertEqual(self.loader.flash[x.SECTORS :], b"F" * (x.FLASH - x.SECTORS))

    def test_no_marker_no_reset(self):
        self.enterContext(patch.object(x, "serial_port"))
        self.enterContext(patch.object(x.select, "select", return_value=([91], [], [])))
        self.enterContext(
            patch.object(
                os, "read", side_effect=[b"XDRIVE DFU1 GATE_OFF timing junk\n", b""]
            )
        )
        write = self.enterContext(patch.object(os, "write"))
        with self.assertRaises(ValueError):
            x.handshake(self.board)
        write.assert_not_called()

    def test_wrong_or_short_backup_never_writes(self):
        for i, data in enumerate((b"T" * x.FLASH, b"F" * 2048)):
            self.loader.flash = data
            folder = self.root / str(i)
            folder.mkdir()
            with self.assertRaises(ValueError):
                x.flash(self.loader, folder, self.expected, firmware())
            self.assertFalse(self.loader.programmed)

    def test_corrupted_tail_stays_in_dfu(self):
        self.loader.damage = True
        with self.assertRaisesRegex(ValueError, "verification failed"):
            x.flash(self.loader, self.root, self.expected, firmware())
        self.assertFalse(self.loader.left)
        self.assertFalse((x.BACKUPS / "last-verified").exists())

    def test_manual_bootstrap_requires_timing(self):
        self.image.write_bytes(firmware(True))
        with self.assertRaisesRegex(ValueError, "Bootstrap"):
            x.update(self.board, self.image, True, True, self.expected)
