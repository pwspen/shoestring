"""Validate the dedicated Rust DFU package without a board or toolchain."""

import struct
import unittest

from robot import rust_build, xdrive


def raw_image():
    raw = bytearray(b"\xff" * 40000)
    struct.pack_into("<II", raw, 0, 0x20020000, 0x08000189)
    for irq in (18, 28, 67):
        struct.pack_into("<I", raw, 4 * (16 + irq), 0x08000201 + irq * 2)
    return (
        bytes(raw)
        + b"XDrive disabled rehearsal\0XDRIVE RUST1 GATE_OFF \0ENTER DFU \0REHEARSE off="
    )


class RustBuildTest(unittest.TestCase):
    def test_separate_image_and_suffix(self):
        raw = raw_image()
        blob = rust_build.package(raw)
        self.assertEqual(xdrive.validated_payload(blob), raw)
        with self.assertRaises(ValueError):
            xdrive.validate(blob, servo=True)
        with self.assertRaisesRegex(ValueError, "CRC"):
            rust_build.validate(bytes([blob[0] ^ 1]) + blob[1:])

    def test_reject_bad_size_vectors_or_protocol(self):
        raw = raw_image()
        for bad in (
            raw[:32768],
            raw + b"x" * 10000,
            raw[:4] + bytes(4) + raw[8:],
            raw[:136] + bytes(4) + raw[140:],
            raw.replace(b"ENTER DFU ", b""),
            raw.replace(b"RUST1", b"RUST0"),
            raw + b"RUN SERVO7 ",
            raw + xdrive.MARKER,
        ):
            with self.assertRaises(ValueError):
                rust_build.package(bad)
