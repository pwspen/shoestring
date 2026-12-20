"""Offline replay of USB diagnostics, with no serial writes."""

import unittest
import zlib
from dataclasses import replace

from robot.dashboard.motor import Sample
from robot.dashboard.motor_trace import ROW, TraceReader


def packets(count=601):
    header = f"TRACE4 B 30000 38000 {count} 1 250 250 480 480 200 2000000 1961000 1 5968\n".encode()
    yield header
    crc = zlib.crc32(header)
    for i in range(0, count, 2):
        data = b"".join(
            ROW.pack(
                0,
                93,
                70,
                -480,
                465,
                1563,
                2005,
                1961,
                1616,
                -155,
                0,
                0,
                6 + int(j >= count - 600),
                64,
            )
            for j in range(i, min(count, i + 2))
        )
        crc = zlib.crc32(data, crc)
        yield b"TRACE4 D %d %s\n" % (i, data.hex().encode())
    yield b"TRACE4 E 30000 %d\n" % crc


DECAY = b"SERVO4 38400 5 0 0 1616 0 -1550 93 70 0 1563 6600 30000 64 465 -480 160 180 0 DECAY\r\n"
SAMPLE = replace(Sample.parse(DECAY), gate_off=True)


class TraceTest(unittest.TestCase):
    def test_signed_readings_and_odd_final_packet(self):
        reader = TraceReader()
        for line in packets():
            result = reader.feed(line, SAMPLE)
        self.assertEqual(result["count"], 601)
        self.assertEqual(result["rows"][-1][1:5], (93, 70, -480, 465))
        self.assertEqual(result["rows"][-1][9], -155)
        self.assertEqual(result["rows"][0][12], 6)
        self.assertEqual(result["rows"][1][12], 7)

    def test_reject_corrupt_and_mixed_transfers(self):
        data = list(packets())
        for change in (
            [data[0], data[2]],
            [data[0], data[1], data[1]],
            [data[0].replace(b"601", b"1025")],
            [data[0], b"TRACE4 D 0 zz\n"],
            [data[0], data[-1]],
            [*data[:-1], b"TRACE4 E 30000 0\n"],
            [data[0].replace(b"30000", b"20000")],
        ):
            reader = TraceReader()
            for line in change:
                result = reader.feed(line, SAMPLE)
            self.assertIn("error", result)
            self.assertIsNone(reader.header)

    def test_gate_and_report_must_match(self):
        for sample in (
            None,
            replace(SAMPLE, gate_off=False),
            replace(SAMPLE, version=3),
            replace(SAMPLE, fault="PIN"),
        ):
            reader = TraceReader()
            self.assertIsNone(reader.feed(next(packets()), sample))
            self.assertIsNone(reader.header)
        for sample in (replace(SAMPLE, q=94), replace(SAMPLE, fault="TRACK_Q")):
            reader = TraceReader()
            for line in packets():
                result = reader.feed(line, sample)
            self.assertIn("error", result)
