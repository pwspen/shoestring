import tempfile
import unittest
from collections import deque
from pathlib import Path
from unittest.mock import patch

from robot import kb2040 as kb
from robot.dashboard import force


class Link:
    def __init__(self):
        self.sent = []
        self.lines = deque()
        self.time = 0
        self.closed = False

    def write(self, data):
        self.sent.append(data)
        self.lines.append(b"OK 1 981 0 0 0\n")

    def feed(self, raw, pos="981", status="0", count=10):
        for _ in range(count):
            self.time += 92000
            self.lines.append(f"S {self.time} {raw} 1 {pos} {status} -135 0\n".encode())

    @property
    def in_waiting(self):
        return bool(self.lines)

    def readline(self):
        return self.lines.popleft()

    def reset_input_buffer(self):
        self.lines.clear()

    def close(self):
        self.closed = True


class ForceTest(unittest.TestCase):
    def setUp(self):
        self.link = Link()
        self.bench = force.Bench()
        folder = self.enterContext(tempfile.TemporaryDirectory())
        self.enterContext(patch.object(kb, "SCALE", Path(folder) / "scale.json"))
        self.enterContext(patch.object(kb, "port", return_value="KB2040"))
        self.enterContext(patch.object(force.serial, "Serial", return_value=self.link))
        self.addCleanup(self.bench.close)
        self.session = self.bench.request({"action": "connect"})

    def send(self, action="poll", **fields):
        self.session = self.bench.request(
            {
                "token": self.session["token"],
                "sequence": self.session["sequence"],
                "action": action,
                **fields,
            }
        )
        return self.session

    def test_only_current_owner_can_jog(self):
        for data in (
            {"action": "connect"},
            {"action": "poll", "speed": 30},
            {
                "action": "poll",
                "token": self.session["token"],
                "sequence": 0,
                "speed": 30,
            },
        ):
            with self.assertRaises(ValueError):
                self.bench.request(data)
        self.assertTrue(self.send(speed=10)["message"])
        self.link.feed(123)
        self.assertEqual(len(self.send(speed=-40)["rows"]), 10)
        self.send()
        self.send("off")
        self.assertEqual(
            self.link.sent,
            [b"watch 1\n", b"bench 1\n", b"drive 1 -40\n", b"hold 1\n", b"off 1\n"],
        )
        self.send("disconnect")
        self.assertTrue(self.link.closed)

    def test_limits_and_missing_feedback(self):
        self.link.feed(30, "-", "-")
        self.assertTrue(self.send(speed=20)["message"])
        self.link.feed(30, status="2")
        self.assertTrue(self.send(speed=20)["message"])
        self.link.feed(30)
        self.bench.last -= 1
        self.assertTrue(self.send(speed=20)["message"])
        with self.assertRaises(ValueError):
            self.send(speed=101)
        self.assertEqual(self.link.sent, [b"watch 1\n", b"bench 1\n"])
        self.assertTrue(self.link.closed)

    def test_load_and_speed_renewal(self):
        self.link.feed(123)
        self.assertEqual(self.send(speed=10)["rows"][-1][-1], -13.5)
        self.send(speed=100)
        self.bench.last -= 0.23
        self.assertTrue(self.send(speed=100)["message"])
        self.assertEqual(
            self.link.sent[-3:], [b"drive 1 10\n", b"renew 1 100\n", b"hold 1\n"]
        )

    def test_legacy_board_disables_drive(self):
        self.link.lines.append(b"S 123 123 1 981 0\n")
        reply = self.send(speed=100)
        self.assertFalse(reply["extended"])
        self.assertTrue(reply["message"])
        self.assertEqual(self.link.sent[-1], b"bench 1\n")

    def test_disconnect_holds_before_close(self):
        self.link.feed(123)
        self.send(speed=-35)
        self.send("disconnect")
        self.assertEqual(self.link.sent[-1], b"hold 1\n")

    def test_expiry(self):
        self.bench.last -= 4
        self.bench._expire()
        self.assertTrue(self.link.closed)
        with self.assertRaises(ValueError):
            self.send()

    def test_capture_and_refit(self):
        self.link.feed(8388607)
        self.assertTrue(self.send("add", grams=100)["message"])
        self.link.feed(51000, count=9)
        self.link.feed(51001, count=1)
        self.assertTrue(self.send("add", grams=-1)["message"])
        self.assertNotIn("zero", self.send("add", grams=0)["scale"])
        self.assertTrue(self.send("add", grams=500)["message"])
        self.link.feed(41000)
        scale = self.send("add", grams=500)["scale"]
        self.assertEqual(kb.reading(scale, 41000), "4.9033 N")
        self.link.feed(30500)
        updated = self.send("add", grams=1000)["scale"]
        self.assertNotEqual(updated["zero"], scale["zero"])
        self.assertEqual(force.load(), updated)
        self.assertEqual(self.send("remove", index=2)["scale"], scale)
        self.assertNotIn("zero", self.send("remove", index=0)["scale"])
        self.assertEqual(self.link.sent, [b"watch 1\n", b"bench 1\n"])

    def test_reject_noise_and_duplicate_weights(self):
        for points in ([[1, 0, 5], [20, 500, 1]], [[1, 20, 0], [500, 20, 0]]):
            self.assertNotIn("newtons_per_count", force.fit(points))
