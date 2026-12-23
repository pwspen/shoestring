import struct
import unittest
from unittest.mock import Mock

from robot.kb2040 import calibrate, command, reading, samples
from robot.kb2040_build import uf2


class BenchTest(unittest.TestCase):
    def test_signed_scale(self):
        scale = calibrate({}, [999, 1001], None)
        self.assertEqual(reading(scale, 123), "uncalibrated")
        scale = calibrate(scale, [-99, -101], 500)
        self.assertEqual(reading(scale, -100), "4.9033 N")
        self.assertEqual(reading(calibrate(scale, [100], None), 100), "0.0000 N")
        self.assertEqual(reading(scale, None), "missing")
        self.assertEqual(reading(scale, 8388607), "saturated")

    def test_bad_reference(self):
        scale = calibrate({}, [1, 2, 3], None)
        for values in ([1, 2], [100, 200], [None], [8388607]):
            with self.assertRaises(ValueError):
                calibrate(scale, values, 500)

    def test_mixed_stream(self):
        link = Mock()
        link.readline.side_effect = [
            b"S 1 2 3 4 0\n",
            b"OK 3 4 0 1 0\n",
            b"S 10 - 3 - -\n",
            b"S 20 -17 3 4 0\n",
        ]
        self.assertIn("ticks=4", command(link, "watch 3"))
        link.write.assert_called_once_with(b"watch 3\n")
        stream = samples(link)
        self.assertIsNone(next(stream)[1])
        self.assertEqual(next(stream), (20, -17, "3", "4", "0"))

    def test_rom_blocks(self):
        with self.assertRaises(ValueError):
            uf2(bytes(512))
        raw = bytes(256) + struct.pack("<II", 0x20042000, 0x10000109) + b"ab"
        data = uf2(raw)
        self.assertEqual(len(data), 1024)
        self.assertEqual(
            struct.unpack_from("<5I", data, 512 + 12),
            (0x10000100, 256, 1, 2, 0xE48BFF56),
        )
        self.assertEqual(data[544:554], raw[256:])
