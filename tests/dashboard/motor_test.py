"""Exercise the supervised session without accessing USB."""

import threading
import time
import unittest
from dataclasses import replace
from unittest.mock import MagicMock, Mock, patch

from robot.dashboard import motor, motor_schema
from tests.dashboard.rust_motor_test import IDLE, RUN, checked

CONFIG = dict(RUN, speed=1000, travel=90000, duration=30000)
REPORT = IDLE.replace(b"50001 0 1 1 1 ", b"30000 0 1 1 1616 ")
OFFSETS = (
    b"RUST1 30400 2 0 1 1616 0 0 0 0 0 1564 3300 30000 0 0 0 160 180 0 0 0 0 0 0 0\n"
)


class MotorTest(unittest.TestCase):
    def setUp(self):
        self.m = motor.Motor()
        self.m._configure()
        self.m.port = Mock()
        self.m.port.write.side_effect = len
        self.m.token = "owner"
        self.m.seq = 0
        self.m.received = time.monotonic()
        self.s = checked(self.m, CONFIG, motor.Sample.parse(REPORT))
        self.path = f"PATH {self.m.profile.header} "
        self.m.samples.append(self.s)
        self.addCleanup(self.m.close)

    def request(self, action, **kw):
        if action == "start" and kw.get("settings") == CONFIG:
            kw["identity"] = self.m.profile.identity
        return self.m.request(
            dict(
                token="owner",
                action=action,
                tick=self.m.samples[-1].tick,
                seq=self.m.seq + 1,
                **kw,
            )
        )

    def test_connected_geometry_comes_from_board_and_legacy_is_unknown(self):
        with (
            patch.object(motor.xdrive, "paired"),
            patch.object(motor.serial, "Serial") as serial,
            patch.object(motor.os, "fstat"),
            patch.object(motor.os.path, "samestat", return_value=True),
        ):
            port = serial.return_value
            crc = self.m.schema["firmware"]["crc"]
            body = f"RUST off=1 config={crc}".encode()
            port.read_until.side_effect = [
                body + b" design=678 lower_um=297000 upper_um=457000\n",
                body + b"\n",
            ]
            self.assertEqual(
                motor.connect(self.m.telemetry)[2],
                {"design": 678, "lower_um": 297000, "upper_um": 457000},
            )
            self.assertEqual(motor.connect(self.m.telemetry)[2], {})
            port.write.assert_called_with(b"PROFILE\n")

    def test_exclusive_connect_and_old_stream_cannot_close_new_session(self):
        self.m.close()
        port = MagicMock()
        with (
            patch.object(motor, "connect", return_value=(port, None, {})) as usb,
            patch.object(threading, "Thread"),
        ):
            token = self.m.request(
                {"action": "connect", "revision": self.m.schema["revision"]}
            )["token"]
            self.assertTrue(token)
            self.assertNotEqual(token, "owner")
            self.m.close("owner")
            with self.assertRaisesRegex(ValueError, "already in use"):
                self.m.request(
                    {"action": "connect", "revision": self.m.schema["revision"]}
                )
            usb.assert_called_once()
            self.m.close(token)
            port.close.assert_called_once()

    def test_stream_is_passive_and_stops_before_lease_expires(self):
        events = self.m.stream("owner")
        self.assertEqual(next(events)["samples"][0]["tick"], 30000)
        self.request("start", settings=CONFIG, stream=True)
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
        self.request("start", settings=CONFIG, stream=True)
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
        self.request("start", settings=CONFIG, stream=True)
        for tick in (30400, 32400):
            self.m.samples.append(replace(self.s, state="drive", run=30000, tick=tick))
        self.m.request(
            {"action": "keep", "token": "owner", "seq": 2, "tick": 30400, "run": 30000}
        )
        self.m.port.write.assert_called_with(b"STOP\n")
        self.assertIsNone(self.m.run)

    def test_only_a_formula_carries_a_target(self):
        for mode in range(3):
            values = dict(CONFIG, mode=mode, b0=CONFIG["b0"] if mode else 0)
            self.assertTrue(motor.settings(values).startswith(f"{mode} 0 "))
            with self.assertRaisesRegex(ValueError, "as a formula"):
                motor.settings(dict(values, goal=1))
        with self.assertRaisesRegex(ValueError, "as a formula"):
            self.request("start", settings=dict(CONFIG, travel=80000))

    def test_wire_bounds(self):
        for key, (low, high) in motor_schema.bounds().items():
            for value in (True, low - 1, high + 1, "STOP\n", 1.2):
                with self.assertRaises(ValueError):
                    motor.settings({**CONFIG, key: value})
        for v in [None, {}, dict(CONFIG, extra=True)]:
            with self.assertRaises(ValueError):
                motor.settings(v)
        for ms in (0, 1, 7200000):
            self.assertIn(f" 480 {ms} ", motor.settings(dict(CONFIG, duration=ms)))
        with self.assertRaises(ValueError):
            motor.settings(dict(CONFIG, duration=-1))

    def test_non_rust_report_closes_session(self):
        port = self.m.port
        self.m.last_request = time.monotonic()
        port.read_until.side_effect = [REPORT.replace(b"RUST1", b"UNKNOWN")]
        self.m._reader(port)
        self.assertIn("Invalid Rust report", self.m.error)
        port.write.assert_called_once_with(b"READ\n")
        port.close.assert_called_once()

    def test_poll_is_passive_and_no_unacknowledged_drive(self):
        self.assertEqual(self.request("poll")["samples"][-1]["state"], "idle")
        self.request("keep")
        self.m.port.write.assert_not_called()
        self.request("test")
        self.m.port.write.assert_called_once_with(b"TEST RUST1 30000\n")
        self.m.samples.append(replace(self.s, checked=0))
        with self.assertRaises(ValueError):
            self.request("start", settings=CONFIG)
        self.assertIsNone(self.m.port)

    def test_hold_and_release(self):
        port = self.m.port
        self.request("start", settings=CONFIG)
        port.write.assert_called_once_with(
            f"{self.path}RUN RUST1 30000 {motor.settings(CONFIG)}\n".encode()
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
                return OFFSETS
            done.wait(1)
            return b""

        def write(packet):
            if b"RUN " in packet:
                sent.set()
            return len(packet)

        port.read_until.side_effect = read_until
        port.write.side_effect = write
        reader = threading.Thread(target=self.m._reader, args=(port,))
        reader.start()
        try:
            reply = self.request("start", settings=CONFIG)
            ack = reply["samples"][-1]
            self.assertEqual((ack["state"], ack["run"]), ("offsets", 30000))
            self.request("poll")
            self.assertEqual(
                sum(c.args[0] != b"READ\n" for c in port.write.call_args_list), 1
            )
            self.request("keep")
            port.write.assert_any_call(b"KEEP 30400 30000\n")
        finally:
            self.m.close()
            done.set()
            reader.join()

    def test_release_before_ack_ignores_late_hold_signals(self):
        port = self.m.port
        self.request("start", settings=CONFIG, stream=True)
        self.request("stop", stream=True)
        self.m.samples.append(replace(self.s, tick=30400, state="offsets", run=30000))
        self.request("keep", stream=True, run=30000)
        port.write.assert_called_with(b"STOP\n")
        self.assertEqual(port.write.call_count, 2)
        self.assertIsNone(self.m.run)

    def test_disconnect_before_ack_still_stops(self):
        port = self.m.port
        self.request("start", settings=CONFIG)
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
                        "settings": CONFIG,
                        "tick": self.s.tick,
                    }
                )
        self.m.port.write.assert_called_once_with(b"STOP\n")
        self.m.received -= 0.1
        with self.assertRaises(ValueError):
            self.request("start", settings=CONFIG)
        self.assertIsNone(self.m.port)

    def test_requires_rust_image_and_fresh_info(self):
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
            REPORT[:16],
            REPORT[16:],
            REPORT,
        ]
        self.m._reader(port)
        self.assertEqual(
            list(self.m.samples),
            [
                replace(
                    self.s,
                    gate_off=True,
                    formula_checked=False,
                    shaft_mdeg=0,
                    link_mdeg=0,
                )
            ],
        )
        self.assertIn("stalled", self.m.error)
        port.close.assert_called_once()

    def test_older_firmware_does_not_receive_silent_test_or_lose_usb(self):
        self.m.board_design = self.m.schema["hardware"]["controller"] ^ 1
        port = self.m.port
        with self.assertRaisesRegex(ValueError, "Update the pendulum firmware"):
            self.request("test", balance=True)
        port.write.assert_not_called()
        port.close.assert_not_called()
        self.assertIs(self.m.port, port)

    def test_balance_rehearsal_run_and_keep(self):
        self.m.board_design = self.m.schema["hardware"]["controller"]
        self.s = replace(self.s, formula_checked=False)
        self.m.samples.append(self.s)
        self.request("test", balance=True)
        self.m.port.write.assert_called_with(b"TEST RUST1 30000 7\n")
        spec = self.m.schema["modes"]["balance"]
        self.m.samples.append(replace(self.s, teach=-15, balance_design=spec["design"]))
        settings = dict(self.m.schema["packet"], mode=7, **spec["fixed"])
        self.request(
            "start",
            settings=settings,
            balance={"zero": -15, "run": self.s.run},
            stream=True,
        )
        packet = self.m.port.write.call_args.args[0].decode()
        self.assertTrue(packet.startswith("RUN RUST1 30000 7 0 1000 "))
        self.assertTrue(packet.endswith(f" -15 {spec['design']}\n"))
        self.m.samples.append(motor.Sample.parse(OFFSETS))
        self.request("keep", run=30000)
        self.m.port.write.assert_called_with(b"KEEP 30400 30000\n")
        self.request("stop")
        self.m.port.write.assert_called_with(b"STOP\n")
