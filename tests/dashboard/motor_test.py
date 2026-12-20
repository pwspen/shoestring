"""Exercise the supervised session without accessing USB."""

import threading
import time
import unittest
from dataclasses import replace
from unittest.mock import Mock, patch

from robot.dashboard import motor
from tests.dashboard.motor_trace_test import DECAY, packets

CONFIG = {
    "mode": 1,
    "goal": 250,
    "ma": 200,
    "mrpm": 1000,
    "mv": 480,
    "ms": 0,
    "cp": 550,
    "ci": 1150,
    "vp": 160,
    "vi": 500,
    "vd": 0,
    "pp": 8,
}
REPORT = b"SERVO2 30000 0 1 1 1616 0 0 0 0 0 1564 7100 0 0 OK\r\n"
ADJUSTABLE = dict(CONFIG, mv=5100, md=480, qe=210, de=180, travel=90000, accel=7500)
SERVO3 = b"SERVO3 30000 0 1 1 1616 0 0 0 0 0 1564 7100 0 0 0 0 160 180 OK\r\n"
SERVO4 = b"SERVO4 30000 0 1 1 1616 0 0 0 0 0 1564 7100 0 0 0 0 160 180 0 OK\r\n"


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

    def test_shared_limits_and_optional_auto_stop(self):
        for sign in (-1, 1):
            for mode, cap in enumerate([7000, 60000, 6000]):
                for ms in (0, 100, 20000, 3600000):
                    values = dict(
                        CONFIG,
                        mode=mode,
                        goal=sign * cap,
                        ma=7000,
                        mrpm=60000,
                        mv=3000,
                        ms=ms,
                    )
                    self.assertEqual(
                        motor.settings(values),
                        f"{mode} {sign * cap} 7000 60000 3000 {ms} 550 1150 160 500 0 8",
                    )
                    with self.assertRaises(ValueError):
                        motor.settings(dict(values, goal=sign * (cap + 1)))
        for ms in (1, 99, 3600001):
            with self.assertRaises(ValueError):
                motor.settings(dict(CONFIG, ms=ms))

    def test_diagnostics_preserve_warning_bits_and_exact_stop(self):
        for warning in (1, 2, 4, 8, 16, 32, 63):
            sample = motor.Sample.parse(
                REPORT.replace(b"0 OK", f"{warning} OK".encode())
            )
            self.assertEqual((sample.warnings, sample.fault), (warning, "OK"))
        fault = REPORT.replace(b"30000 0 1 1", b"30000 5 0 0").replace(
            b"0 OK", b"4 FEEDBACK_LOST"
        )
        sample = motor.Sample.parse(fault)
        self.assertEqual(
            (sample.state, sample.warnings, sample.fault), ("fault", 4, "FEEDBACK_LOST")
        )
        with self.assertRaises(ValueError):
            motor.Sample.parse(REPORT.replace(b"0 OK", b"64 OK"))

    def test_servo3_uses_one_validated_packet_for_all_run_limits(self):
        self.m.samples.clear()
        self.m.samples.append(motor.Sample.parse(SERVO3))
        self.request("test")
        self.m.port.write.assert_called_with(b"!\nTEST SERVO3 30000\n")
        self.request("start", settings=ADJUSTABLE, stream=True)
        self.m.port.write.assert_called_with(
            b"!\nRUN SERVO3 30000 1 250 200 1000 5100 0 550 1150 160 500 0 8 480 210 180 90000 7500\n"
        )

    def test_post_stop_diagnostics_deliver_once_without_writing_to_usb(self):
        port = self.m.port
        self.m.samples.clear()
        self.m.last_request = time.monotonic()
        marker = b"XDRIVE DFU1 GATE_OFF servo\n"
        port.read_until.side_effect = [
            marker,
            b"TRACE4 READY\n",
            DECAY,
            *packets(),
            marker,
            b"TRACE4 READY\n",
            DECAY,
            OSError("detached"),
        ]
        self.m._reader(port)
        self.assertTrue(self.m.samples[-1].gate_off)
        self.assertTrue(self.m.samples[-1].recorder)
        self.assertEqual(self.m.trace["fault"], "DECAY")
        self.m.port = port
        events = self.m.stream("owner")
        self.assertEqual(len(next(events)["trace"]["rows"]), 601)
        self.m.samples.append(replace(self.m.samples[-1], tick=39000))
        self.assertNotIn("trace", next(events))
        port.write.assert_not_called()

    def test_servo7_sustained_limit_and_response_block(self):
        prefix = SERVO4.replace(b"SERVO4", b"SERVO7").split(b" OK")[0]
        idle = prefix + b" 0 0 0 0 158 0 0 0 0 0 OK"
        self.m.samples.append(motor.Sample.parse(idle))
        command = {k: v for k, v in ADJUSTABLE.items() if k not in motor.MOTION_PID}
        command.update(response=500, observer=10, b0=14600, sustain=100)
        self.request("test")
        self.m.port.write.assert_called_with(b"!\nTEST SERVO7 30000\n")
        self.request("start", settings=command, stream=True)
        self.m.port.write.assert_called_with(
            b"!\nRUN SERVO7 30000 1 250 200 1000 5100 0 550 1150 480 210 180 90000 7500 500 10 14600 100\n"
        )
        for value in (201, 0, True):
            with self.assertRaises(ValueError):
                motor.settings(command | {"sustain": value}, 7)
        with self.assertRaises(ValueError):
            motor.settings(command, 6)
        fault = (
            prefix.replace(b"30000 0", b"30000 5")
            + b" 0 -55 22 0 129 2 0 -350 -28 191 Q_RESPONSE"
        )
        s = motor.Sample.parse(fault)
        self.assertEqual(
            (
                s.predicted_q_ma,
                s.residual_rms_ma,
                s.block_request_ma,
                s.block_q_ma,
                s.block_rail_ticks,
            ),
            (-55, 22, -350, -28, 191),
        )
        for bad in (
            fault.replace(b"191 ", b"201 "),
            fault.replace(b"129 2", b"129 64"),
            fault.replace(b"-55 ", b""),
            idle.replace(b"158 ", b"1050 "),
        ):
            with self.assertRaises(ValueError):
                motor.Sample.parse(bad)

    def test_servo6_motion_requires_gain_and_separate_wire_format(self):
        report = SERVO4.replace(b"SERVO4", b"SERVO6").replace(b"0 OK", b"0 -324 OK")
        sample = motor.Sample.parse(report)
        self.assertEqual(sample.disturbance_mrad_s2, -324)
        self.m.samples.append(sample)
        command = {
            k: v for k, v in ADJUSTABLE.items() if k not in ("vp", "vi", "vd", "pp")
        }
        command.update(response=500, observer=10, b0=1234)
        self.request("test")
        self.m.port.write.assert_called_with(b"!\nTEST SERVO6 30000\n")
        self.request("start", settings=command, stream=True)
        self.m.port.write.assert_called_with(
            b"!\nRUN SERVO6 30000 1 250 200 1000 5100 0 550 1150 480 210 180 90000 7500 500 10 1234\n"
        )
        for bad in (
            ADJUSTABLE,
            command | {"b0": 0},
            command | {"mode": 0, "goal": 100},
            command | {"b0": 9},
            command | {"b0": 100001},
            command | {"observer": 51},
            command | {"response": 99},
            command | {"mode": 2, "response": 100, "observer": 18},
        ):
            with self.assertRaises(ValueError):
                motor.settings(bad, 6)
        motor.settings(command | {"mode": 0, "goal": 100, "b0": 0}, 6)
        motor.settings(command | {"mode": 2, "response": 100, "observer": 19}, 6)
        with self.assertRaises(ValueError):
            motor.settings(command, 5)
        for bad in (
            report.replace(b"-324 ", b""),
            report.replace(b"-324", b"2147483648"),
            report.replace(b"SERVO6", b"SERVO5"),
        ):
            with self.assertRaises(ValueError):
                motor.Sample.parse(bad)

    def test_servo5_warning_and_command_version(self):
        report = SERVO4.replace(b"SERVO4", b"SERVO5")
        self.m.samples.clear()
        self.m.samples.append(
            motor.Sample.parse(report.replace(b"7100 0 0 ", b"7100 0 1023 "))
        )
        self.assertEqual(self.m.samples[-1].warnings, 1023)
        self.request("test")
        self.m.port.write.assert_called_with(b"!\nTEST SERVO5 30000\n")
        self.request("start", settings=ADJUSTABLE, stream=True)
        self.m.port.write.assert_called_with(
            b"!\nRUN SERVO5 30000 1 250 200 1000 5100 0 550 1150 160 500 0 8 480 210 180 90000 7500\n"
        )
        for tag, mask in ((report, 1024), (SERVO4, 128)):
            with self.assertRaises(ValueError):
                motor.Sample.parse(
                    tag.replace(b"7100 0 0 ", f"7100 0 {mask} ".encode())
                )

    def test_servo4_velocity_gain_and_input_current(self):
        self.m.samples.clear()
        self.m.samples.append(motor.Sample.parse(SERVO4))
        self.request("test")
        self.m.port.write.assert_called_with(b"!\nTEST SERVO4 30000\n")
        high = dict(ADJUSTABLE, vp=10000)
        self.request("start", settings=high, stream=True)
        self.m.port.write.assert_called_with(
            b"!\nRUN SERVO4 30000 1 250 200 1000 5100 0 550 1150 10000 500 0 8 480 210 180 90000 7500\n"
        )
        for version, values in ((2, CONFIG), (3, ADJUSTABLE), (4, ADJUSTABLE)):
            for vp in (9, 10001 if version == 4 else 501):
                with self.assertRaises(ValueError):
                    motor.settings(dict(values, vp=vp), version)
        negative = motor.Sample.parse(
            b"SERVO4 30400 3 0 1 1616 0 2350 -100 15 -120 1564 7100 30000 0 5 1000 160 180 -6 OK"
        )
        self.assertEqual((negative.version, negative.bridge_ma), (4, -6))
        self.assertIsNone(motor.Sample.parse(SERVO3).bridge_ma)
        for bad in (
            SERVO3.replace(b"SERVO3", b"SERVO4"),
            SERVO4.replace(b"SERVO4", b"SERVO3"),
            SERVO4.replace(b"0 OK", b"7001 OK"),
        ):
            with self.assertRaises(ValueError):
                motor.Sample.parse(bad)

    def test_servo3_limits_and_version_boundaries(self):
        for key, (low, high) in motor.RUN_BOUNDS.items():
            for value in (True, low - 1, high + 1, "1"):
                with self.assertRaises(ValueError):
                    motor.settings({**ADJUSTABLE, key: value}, 3)
        for sign in (-1, 1):
            values = dict(ADJUSTABLE, mode=2, goal=sign * 359999, travel=360000)
            self.assertIn(str(sign * 359999), motor.settings(values, 3))
            with self.assertRaises(ValueError):
                motor.settings(dict(values, travel=359999), 3)
        with self.assertRaises(ValueError):
            motor.settings(CONFIG, 3)
        with self.assertRaises(ValueError):
            motor.settings(ADJUSTABLE, 2)
        for bad in (
            REPORT.replace(b"SERVO2", b"SERVO3"),
            SERVO3.replace(b"SERVO3", b"SERVO2"),
            SERVO3.replace(b"160 180", b"160 251"),
        ):
            with self.assertRaises(ValueError):
                motor.Sample.parse(bad)

    def test_servo3_latched_voltage_and_tolerances(self):
        s = motor.Sample.parse(
            b"SERVO3 31000 5 0 0 1616 0 4577 104 82 267 1564 6552 30000 64 -321 480 160 180 TRACK_Q"
        )
        self.assertEqual(
            (s.version, s.vd_mv, s.vq_mv, s.qe, s.de, s.warnings, s.fault),
            (3, -321, 480, 160, 180, 64, "TRACK_Q"),
        )

    def test_older_firmware_does_not_receive_commands(self):
        port = self.m.port
        self.m.last_request = time.monotonic()
        port.read_until.side_effect = [REPORT.replace(b"SERVO2", b"SERVO1")]
        self.m._reader(port)
        self.assertIn("Install SERVO3", self.m.error)
        port.write.assert_not_called()

    def test_poll_is_passive_and_no_unacknowledged_drive(self):
        self.assertEqual(self.request("poll")["samples"][-1]["state"], "idle")
        self.request("keep")
        self.m.port.write.assert_not_called()
        self.request("test")
        self.m.port.write.assert_called_once_with(b"!\nTEST SERVO2 30000\n")
        self.m.samples.append(replace(self.s, checked=0))
        with self.assertRaises(ValueError):
            self.request("start", settings=CONFIG)
        self.assertIsNone(self.m.port)

    def test_hold_and_release(self):
        port = self.m.port
        self.request("start", settings=CONFIG)
        port.write.assert_called_once_with(
            b"!\nRUN SERVO2 30000 1 250 200 1000 480 0 550 1150 160 500 0 8\n"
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
                return b"SERVO2 30400 2 0 1 1616 0 0 0 0 0 1564 3300 30000 0 OK\r\n"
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
            reply = self.request("start", settings=CONFIG)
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
        self.assertEqual(list(self.m.samples), [replace(self.s, gate_off=True)])
        self.assertIn("stalled", self.m.error)
        port.close.assert_called_once()
