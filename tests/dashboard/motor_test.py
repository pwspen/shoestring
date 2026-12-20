"""Exercise the supervised session without accessing USB."""

import threading
import time
import unittest
from dataclasses import replace
from unittest.mock import Mock, patch

from robot.dashboard import motor

CONFIG = {
    "mode": 1,
    "goal": 250,
    "ma": 200,
    "mrpm": 1000,
    "mv": 480,
    "ms": 1000,
    "cp": 550,
    "ci": 1150,
    "vp": 160,
    "vi": 500,
    "vd": 0,
    "pp": 8,
}
REPORT = b"SERVO1 30000 0 1 1 1616 0 0 0 0 0 1564 7100 0 OK\r\n"


class MotorTest(unittest.TestCase):
    def setUp(self):
        self.m = motor.Motor()
        self.m.port = Mock()
        self.m.port.write.side_effect = len
        self.m.token = "owner"
        self.m.seq = 0
        self.m.received = time.monotonic()
        self.s = motor.Sample.parse(REPORT)
        self.m.samples.append(self.s)
        self.addCleanup(self.m.close)

    def request(self, action, **kw):
        return self.m.request(
            dict(
                token="owner",
                action=action,
                tick=self.m.samples[-1].tick,
                seq=self.m.seq + 1,
                **kw,
            )
        )

    def test_exclusive_connect_and_old_stream_cannot_close_new_session(self):
        self.m.close()
        with patch.object(motor, "connect") as usb, patch.object(threading, "Thread"):
            token = self.m.request({"action": "connect"})["token"]
            self.assertTrue(token)
            self.assertNotEqual(token, "owner")
            self.m.close("owner")
            with self.assertRaisesRegex(ValueError, "already in use"):
                self.m.request({"action": "connect"})
            usb.assert_called_once()
            self.m.close(token)
            usb.return_value.close.assert_called_once()

    def test_stream_is_passive_and_stops_before_lease_expires(self):
        events = self.m.stream("owner")
        self.assertEqual(next(events)["samples"][0]["tick"], 30000)
        self.request("start", settings=CONFIG, secured=True, stream=True)
        for tick in range(30400, 33201, 400):
            sample = replace(self.s, tick=tick, run=30000, state="offsets", ready=0)
            self.m._supervise(sample)
            self.m.samples.append(sample)
            event = next(events)
            self.assertEqual([s["tick"] for s in event["samples"]], [tick])
            if tick < 33200:
                self.assertEqual(self.m.port.write.call_count, 1)
                self.assertFalse(event["notice"])
        self.assertIn("delayed", event["notice"])
        self.request("keep", run=30000)
        self.m.port.write.assert_called_with(b"STOP\n")
        self.assertEqual(self.m.port.write.call_count, 2)
        self.m.close()
        self.assertEqual(next(events), {"error": "Disconnected"})
        self.assertEqual(list(events), [])

    def test_keeps_are_bound_to_run_and_advance_once_across_wrap(self):
        run = 2**32 - 400
        self.m.samples.append(replace(self.s, tick=run))
        self.request("start", settings=CONFIG, secured=True, stream=True)
        self.m.samples.append(replace(self.s, tick=0, run=run, state="offsets"))
        self.request("keep", run=30000, stream=True)
        self.assertEqual(self.m.port.write.call_count, 1)
        self.request("keep", run=run, stream=True)
        self.request("keep", run=run, stream=True)
        self.m.request(
            {"action": "keep", "token": "owner", "seq": 2, "tick": 0, "run": run}
        )
        self.m.port.write.assert_called_with(f"KEEP 0 {run}\n".encode())
        self.assertEqual(self.m.port.write.call_count, 2)
        self.m._supervise(replace(self.s, tick=400, run=run))
        self.assertIsNone(self.m.run)

    def test_late_echo_requests_stop_instead_of_sending_expired_keep(self):
        self.request("start", settings=CONFIG, secured=True, stream=True)
        for tick in (30400, 32400):
            self.m.samples.append(replace(self.s, state="drive", run=30000, tick=tick))
        self.m.request(
            {"action": "keep", "token": "owner", "seq": 2, "tick": 30400, "run": 30000}
        )
        self.m.port.write.assert_called_with(b"STOP\n")
        self.assertIsNone(self.m.run)

    def test_typed_commands_and_both_signs(self):
        for mode, cap in enumerate([200, 1000, 6000]):
            for goal in [-cap, cap]:
                self.assertTrue(
                    motor.settings(dict(CONFIG, mode=mode, goal=goal)).startswith(
                        f"{mode} {goal} "
                    )
                )
            with self.assertRaises(ValueError):
                motor.settings(dict(CONFIG, mode=mode, goal=-cap - 1))
        for key, (low, high) in motor.BOUNDS.items():
            for value in (True, low - 1, high + 1, "STOP\n", 1.2):
                with self.assertRaises(ValueError):
                    motor.settings({**CONFIG, key: value})
        for v in [None, {}, dict(CONFIG, extra=True)]:
            with self.assertRaises(ValueError):
                motor.settings(v)

    def test_poll_is_passive_and_no_unacknowledged_drive(self):
        self.assertEqual(self.request("poll")["samples"][-1]["state"], "idle")
        self.request("keep")
        self.m.port.write.assert_not_called()
        self.request("test")
        self.m.port.write.assert_called_once_with(b"!\nTEST SERVO 30000\n")
        self.m.samples.append(replace(self.s, checked=0))
        with self.assertRaises(ValueError):
            self.request("start", settings=CONFIG, secured=True)
        self.assertIsNone(self.m.port)

    def test_hold_and_release(self):
        port = self.m.port
        self.request("start", settings=CONFIG, secured=True)
        port.write.assert_called_once_with(
            b"!\nRUN SERVO 30000 1 250 200 1000 480 1000 550 1150 160 500 0 8\n"
        )
        self.m.samples.append(
            replace(self.s, tick=30800, run=30000, state="offsets", ready=0)
        )
        self.request("keep")
        port.write.assert_called_with(b"KEEP 30800 30000\n")
        self.request("stop")
        port.write.assert_called_with(b"STOP\n")
        self.request("keep")
        self.assertEqual(port.write.call_count, 3)
        self.request("disconnect")
        port.close.assert_called_once()

    def test_start_returns_ack_without_renewing(self):
        port = self.m.port
        sent = threading.Event()
        done = threading.Event()

        def read_until(size):
            if not sent.wait(1):
                raise OSError("Missing start")
            if port.read_until.call_count == 1:
                return b"SERVO1 30400 2 0 1 1616 0 0 0 0 0 1564 3300 30000 OK\r\n"
            done.wait(1)
            return b""

        def write(packet):
            sent.set()
            return len(packet)

        port.read_until.side_effect = read_until
        port.write.side_effect = write
        reader = threading.Thread(target=self.m._reader, args=(port,))
        reader.start()
        try:
            reply = self.request("start", settings=CONFIG, secured=True)
            ack = reply["samples"][-1]
            self.assertEqual((ack["state"], ack["run"]), ("offsets", 30000))
            self.request("poll")
            self.assertEqual(port.write.call_count, 1)
            self.request("keep")
            port.write.assert_called_with(b"KEEP 30400 30000\n")
        finally:
            self.m.close()
            done.set()
            reader.join()

    def test_disconnect_before_ack_still_stops(self):
        port = self.m.port
        self.request("start", settings=CONFIG, secured=True)
        self.request("disconnect")
        port.write.assert_called_with(b"STOP\n")
        port.close.assert_called_once()

    def test_stale_and_foreign_clients(self):
        self.request("stop")
        for token, seq in [("other", 2), ("owner", 1)]:
            with self.assertRaises(ValueError):
                self.m.request(
                    {
                        "token": token,
                        "action": "start",
                        "seq": seq,
                        "secured": True,
                        "settings": CONFIG,
                        "tick": self.s.tick,
                    }
                )
        self.m.port.write.assert_called_once_with(b"STOP\n")
        self.m.received -= 0.1
        with self.assertRaises(ValueError):
            self.request("start", settings=CONFIG, secured=True)
        self.assertIsNone(self.m.port)

    def test_requires_servo_image_and_fresh_info(self):
        for line in [
            b"bad",
            REPORT.replace(b" 1564 ", b" 999 "),
            REPORT.replace(b" 1616 ", b" -1 "),
        ]:
            with self.assertRaises(ValueError):
                motor.Sample.parse(line)
        port = self.m.port
        self.m.samples.clear()
        self.m.last_request = time.monotonic()
        port.read_until.side_effect = [
            b"XDRIVE DFU1 GATE_OFF servo\n",
            REPORT[:16],
            REPORT[16:],
            REPORT,
        ]
        self.m._reader(port)
        self.assertEqual(list(self.m.samples), [self.s])
        self.assertIn("stalled", self.m.error)
        port.close.assert_called_once()
