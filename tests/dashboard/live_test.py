import struct
import unittest
from io import BytesIO
from unittest.mock import MagicMock

import pyarrow as pa
import rerun as rr

from robot.dashboard import rrd
from robot.dashboard.live import Live


def field(tag: int, data: bytes) -> bytes:
    """Wrap an SDK payload as a length-delimited protobuf field."""
    length = len(data)
    header = bytearray([tag << 3 | 2])
    while length >= 128:
        header.append(length & 127 | 128)
        length >>= 7
    header.append(length)
    return bytes(header) + data


class LiveTest(unittest.TestCase):
    def setUp(self):
        self.live = Live()
        self.live.put(rrd.Record(rrd.STORE, b"id", False, b"info"))

    def read(self, after=""):
        return self.live.read(after, timeout=0)

    def test_slow_tab_skips_missed_frames_without_advancing_another_tab(self):
        static = pa.table({"positions": [[1, 2, 3]]})
        self.live.put(rrd.Record(rrd.ARROW, b"id", False, b"mesh", "/part", static))
        slow, snapshot = self.read()
        self.assertEqual(snapshot, rrd.HEADER + b"infomesh")
        fast = slow
        for i in range(10):
            pose = f"pose{i}".encode()
            self.live.put(rrd.Record(rrd.ARROW, b"id", False, pose, "/body"))
            self.live.put(
                rrd.Record(rrd.ARROW, b"id", False, bytes([i]), "/load", chart=True)
            )
            fast, data = self.read(fast)
            self.assertEqual(data, rrd.HEADER + pose + bytes([i]))
        self.assertEqual(
            self.read(slow), (fast, rrd.HEADER + bytes(range(5, 9)) + b"pose9\x09")
        )
        self.assertEqual(self.read(fast), (fast, b""))
        self.assertEqual(self.read()[1], snapshot + bytes(range(5, 9)) + b"pose9\x09")

    def test_resends_recolor_and_new_run(self):
        def mesh(value):
            static = pa.table({"colors": [value]})
            self.live.put(rrd.Record(rrd.ARROW, b"id", False, value, "/mesh", static))

        mesh(b"red")
        cursor, _ = self.read()
        mesh(b"red")
        self.assertEqual(self.read(cursor), (cursor, b""))
        mesh(b"blue")
        self.assertEqual(self.read(cursor)[1], rrd.HEADER + b"blue")
        self.live.put(rrd.Record(rrd.STORE, b"new", False, b"next"))
        self.live.put(rrd.Record(rrd.ARROW, b"id", False, b"stale", "/body"))
        self.assertEqual(self.read(cursor)[1], rrd.HEADER + b"next")

    def test_reader_accepts_real_sdk_messages_and_preserves_rrd_encoding(self):
        recording = rr.RecordingStream("dashboard_test")
        stream = recording.binary_stream()
        recording.log("model", rr.Points3D([[1, 2, 3]]), static=True)
        recording.set_time("time", duration=0.5)
        recording.log("motor_load", rr.Scalars([1, 2]))
        data = stream.read()
        self.assertTrue(data.startswith(rrd.HEADER))
        offset = len(rrd.HEADER)
        packets = BytesIO()
        while offset + 16 <= len(data):
            kind, length = struct.unpack_from("<QQ", data, offset)
            if not kind:
                break  # footer
            offset += 16
            response = field(1, field(kind, data[offset : offset + length]))
            packets.write(struct.pack(">BI", 0, len(response)) + response)
            offset += length
        packets.seek(0)
        connection = MagicMock()
        response = connection.getresponse.return_value.__enter__.return_value
        response.status = 200
        response.read = packets.read
        for record in rrd.records(connection):
            self.live.put(record)
        self.assertIn("/model", self.live.static)
        self.assertIn("/motor_load", self.live.charts)
        self.assertIn(self.live.charts["/motor_load"][-1][1], data)
