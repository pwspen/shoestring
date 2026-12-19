import json
import tempfile
import threading
import time
import unittest
from collections.abc import Callable
from pathlib import Path

from robot.depth import a010
from robot.depth.a010 import Feed, Frame, Parser, depth_mm, encode


def frame(id: int, side: int = 4) -> Frame:
    return Frame(id, side, side, bytes((id + i) % 256 for i in range(side * side)))


class FakeSerial:
    """Hands out queued bytes and records what's written."""

    def __init__(self) -> None:
        self.pending = bytearray()
        self.writes: list[bytes] = []
        self.closed = False
        self.lock = threading.Lock()
        self.fail = False

    def send(self, data: bytes) -> None:
        with self.lock:
            self.pending += data

    @property
    def in_waiting(self) -> int:
        return len(self.pending)

    def read(self, size: int) -> bytes:
        if self.fail:
            raise OSError("unplugged")
        with self.lock:
            data, self.pending = bytes(self.pending[:size]), self.pending[size:]
        if not data:
            time.sleep(0.005)  # the timeout
        return data

    def write(self, data: bytes) -> int:
        self.writes.append(data)
        return len(data)

    def close(self) -> None:
        self.closed = True


class ParserTest(unittest.TestCase):
    def test_round_trip_in_pieces(self) -> None:
        stream = encode(frame(1)) + encode(frame(2), tail=0xCC) + encode(frame(3))
        parser = Parser()
        got = []
        for i in range(0, len(stream), 7):
            got += parser.feed(stream[i : i + 7])
        self.assertEqual(got, [frame(1), frame(2), frame(3)])
        self.assertEqual(parser.buffer, b"")

    def test_resyncs_after_noise_and_bad_checksums(self) -> None:
        good = encode(frame(5))
        bad = bytearray(encode(frame(6)))
        bad[25] ^= 0xFF
        stream = b"\x12\x00\xff\x00" + bytes(bad) + b"\x00" + good
        self.assertEqual(Parser().feed(stream), [frame(5)])

    def test_drops_repeated_ids_and_size_mismatches(self) -> None:
        wrong = Frame(9, 4, 4, bytes(15))
        stream = encode(frame(7)) + encode(frame(7)) + encode(wrong) + encode(frame(8))
        self.assertEqual(Parser().feed(stream), [frame(7), frame(8)])

    def test_layout_matches_sipeed_host_code(self) -> None:
        packet = encode(frame(0x0102, side=2))
        self.assertEqual(packet[:2], b"\x00\xff")
        self.assertEqual(packet[2:4], (16 + 4).to_bytes(2, "little"))
        self.assertEqual((packet[14], packet[15]), (2, 2))
        self.assertEqual(packet[16:18], b"\x02\x01")
        self.assertEqual(packet[-1], 0xDD)
        self.assertEqual(packet[-2], sum(packet[:-2]) & 0xFF)
        self.assertEqual(len(packet), 20 + 4 + 2)

    def test_depth_units(self) -> None:
        self.assertEqual(depth_mm(100, 9), 900)
        self.assertAlmostEqual(depth_mm(255, 0), 2500, delta=1)
        self.assertEqual(depth_mm(0, 0), 0)

    def test_frame_json(self) -> None:
        data = frame(3, side=2).to_dict()
        self.assertEqual((data["id"], data["rows"], data["cols"]), (3, 2, 2))
        self.assertEqual(data["pixels"], "AwQFBg==")


class FeedTest(unittest.TestCase):
    def setUp(self) -> None:
        self.serial = FakeSerial()
        self.opened: list[str] = []

        def open(port: str) -> FakeSerial:
            self.opened.append(port)
            if port == "/dev/missing":
                raise OSError("no such port")
            return self.serial

        self.feed = Feed(open)
        self.addCleanup(self.feed.stop)
        # Don't wait for the firmware between commands in tests.
        self.addCleanup(setattr, a010, "COMMAND_PAUSE", a010.COMMAND_PAUSE)
        a010.COMMAND_PAUSE = 0

    def frames(self, count: int) -> list[Frame]:
        """The next `count` frames the feed hands out, within a second."""
        got: list[Frame] = []
        seen, deadline = 0, time.monotonic() + 1
        while len(got) < count and time.monotonic() < deadline:
            seen, frame = self.feed.wait(seen, timeout=0.1)
            if frame:
                got.append(frame)
        return got

    def until(self, ready: Callable[[], bool]) -> None:
        deadline = time.monotonic() + 1
        while not ready() and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertTrue(ready())

    def test_configures_streams_and_restores_the_lcd(self) -> None:
        with self.feed.watch("/dev/ttyUSB7", unit=3):
            self.assertEqual(
                self.serial.writes,
                [b"AT+DISP=2\r", b"AT+BINN=1\r", b"AT+UNIT=3\r", b"AT+FPS=19\r"],
            )
            self.serial.send(encode(frame(1)) + encode(frame(2)))
            # Watchers get the latest frame, not every one.
            self.until(lambda: self.feed.status()["frames"] == 2)
            self.assertEqual(self.frames(1), [frame(2)])
            status = self.feed.status()
            self.assertEqual((status["port"], status["unit"]), ("/dev/ttyUSB7", 3))
            self.assertEqual(status["frames"], 2)
            self.assertIsNone(status["error"])
            self.feed.set_unit(0)
            self.assertEqual(self.serial.writes[-1], b"AT+UNIT=0\r")
        self.assertTrue(self.serial.closed)
        self.assertEqual(self.serial.writes[-1], b"AT+DISP=1\r")
        self.assertIsNone(self.feed.status()["port"])

    def test_port_stays_open_for_the_last_watcher(self) -> None:
        with self.feed.watch("/dev/ttyUSB7"):
            with self.feed.watch("/dev/ttyUSB7", unit=2):
                self.assertEqual(self.serial.writes[-1], b"AT+UNIT=2\r")
            self.assertFalse(self.serial.closed)
            self.assertEqual(self.opened, ["/dev/ttyUSB7"])
        self.assertTrue(self.serial.closed)

    def test_reports_open_and_read_errors(self) -> None:
        with self.feed.watch("/dev/missing"):
            self.assertIn("no such port", self.feed.status()["error"] or "")
            self.assertEqual(self.frames(1), [])
        with self.feed.watch("/dev/ttyUSB7"):
            self.serial.fail = True
            self.until(lambda: self.feed.status()["error"] is not None)
            self.assertIn("unplugged", self.feed.status()["error"] or "")
            self.assertEqual(self.frames(1), [])
        with self.assertRaises(ValueError):
            self.feed.set_unit(10)
        with self.assertRaises(ValueError), self.feed.watch("/dev/ttyUSB7", unit=10):
            pass
        self.assertIsNone(self.feed.status()["port"])

    def test_candidates_skip_the_arms(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            ports = Path(folder) / "ports.json"
            found = a010.candidates(ports)
            arms = {f"arm{i}": p["serial"] for i, p in enumerate(found)}
            ports.write_text(json.dumps(arms))
            self.assertEqual(a010.candidates(ports), [])


if __name__ == "__main__":
    unittest.main()
