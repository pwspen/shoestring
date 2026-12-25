"""Firmware fixture through the same browser lease and serial reader as /motor."""

import time
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock

from robot import protocol
from robot.dashboard import hardware, motor, motor_formula, motor_schema, recording
from robot.dashboard.motor import Motor
from robot.rust_report import Sample

IDLE = (
    Path(__file__).resolve().parents[2] / "firmware/rust/tests/rust1.txt"
).read_bytes()
SCHEMA = motor_schema.load()
MODEL = protocol.encode("model", hardware.model(SCHEMA["hardware"], None))
RUN = {
    "mode": 1,
    "goal": 0,
    "peak": 200,
    "speed": 60000,
    "q_voltage": 480,
    "duration": 0,
    "current_p": 550,
    "current_i": 1150,
    "d_voltage": 480,
    "q_warning": 160,
    "d_warning": 180,
    "travel": 10000,
    "ramp": 5968,
    "response": 500,
    "observer": 10,
    "sustained": 100,
}
DRIVE = b"RUST1 53001 3 0 1 16383 6 125 -90 5 -100 1564 6300 50001 0 11 -42 160 180 -3500 438 20 4 250 0 0\n"


POLL = b"READ\nLOG\n"


def board(*reports):
    """A port that answers each poll with a report and no records."""
    port = Mock()
    port.write.side_effect = len
    port.read.return_value = b"\0"
    port.read_until.side_effect = reports or None
    return port


def settings(values):
    return motor.settings(values, SCHEMA)


def checked(m, config, sample, *, mode="velocity", unit="rpm", expression="0.25"):
    """Pretend the formula was uploaded and its gate-off check just finished."""
    m.profile, _, _ = motor_formula.compile_profile(
        m.schema,
        {"mode": mode, "unit": unit, "expression": expression, "settings": config},
    )
    m.profile_check = sample.run
    return replace(sample, formula_checked=not m.profile.streamed)


class RustMotorTest(unittest.TestCase):
    def setUp(self):
        self.motor = Motor()
        self.motor._configure()
        self.motor.token = "bench"
        self.motor.port = board()
        self.motor.last_request = self.motor.received = time.monotonic()
        self.motor.seq = 0
        self.addCleanup(self.motor.close)

    def request(self, action, **fields):
        m = self.motor
        m.request(
            dict(
                token=m.token,
                seq=m.seq + 1,
                action=action,
                tick=m.samples[-1].tick,
                stream=True,
                **fields,
            )
        )

    def test_encoder_startup_reports(self):
        for code, reason in (
            (2, "ENCODER"),
            (33, "ENCODER_START"),
            (34, "ENCODER_PINS"),
        ):
            line = f"RUST1 2000 5 0 0 0 0 0 0 0 0 1564 3321 0 0 0 0 1 1 0 0 0 0 0 1 {code}\n"
            s = Sample.parse(line.encode())
            self.assertEqual((s.state, s.fault, s.bus), ("fault", reason, 1564))
            self.assertTrue(s.gate_off)
            self.assertFalse(s.ready)

    def test_moving_check_lease_and_stop(self):
        m = self.motor
        timed = dict(RUN, duration=2000)
        m.samples.append(checked(m, timed, Sample.parse(IDLE)))
        m.samples.append(replace(m.samples[-1], speed=-12000))
        self.request("test", identity=m.profile.identity)
        path = f"PATH {m.profile.header} ".encode()
        m.port.write.assert_called_with(path + b"TEST RUST1 50001\n")
        m.samples.append(checked(m, timed, Sample.parse(IDLE)))
        self.request("start", settings=timed, identity=m.profile.identity)
        m.port.write.assert_called_with(
            path
            + b"RUN RUST1 50001 1 0 200 60000 480 2000 550 1150 480 160 180 10000 5968 500 10 100 %s\n"
            % MODEL.encode()
        )
        m.samples.append(Sample.parse(DRIVE))
        self.request("keep", run=50001)
        m.port.write.assert_called_with(b"KEEP 53001 50001\n")
        self.request("stop")
        m.port.write.assert_called_with(b"STOP\n")
        self.request("keep", run=50001)
        self.assertEqual(m.port.write.call_count, 4)

    def test_a_gain_from_other_hardware_is_refused(self):
        m = self.motor
        config = dict(RUN, duration=2000, b0=1)
        m.samples.append(checked(m, config, Sample.parse(IDLE)))
        with self.assertRaisesRegex(ValueError, "Missing motor settings"):
            self.request("start", settings=config, identity=m.profile.identity)

    def test_marking_the_pose_needs_gates_off_and_moves_nothing(self):
        m = self.motor
        m.port.write.reset_mock()
        m.samples.append(Sample.parse(DRIVE))
        with self.assertRaisesRegex(ValueError, "gates off"):
            self.request("mark", degrees=0)
        m.samples.append(Sample.parse(IDLE))
        for bad in (None, "0", True, 361, float("nan")):
            with self.subTest(bad), self.assertRaises(ValueError):
                self.request("mark", degrees=bad)
        self.request("mark", degrees=180)
        self.assertTrue(m.mechanism.marked)
        m.port.write.assert_not_called()
        self.assertIsNotNone(m.port)

    def test_teaching_count_needs_a_check(self):
        self.assertIsNone(Sample.parse(IDLE.rsplit(b" ", 1)[0]).teach)

    def test_polling_does_not_grant_motion(self):
        m = self.motor
        port = m.port
        port.read_until.side_effect = [IDLE[:17], IDLE[17:], DRIVE, OSError("detached")]
        m._reader(port)
        self.assertEqual([s.state for s in m.samples], ["idle", "drive"])
        self.assertTrue(m.samples[0].gate_off)
        s = m.samples[-1]
        self.assertFalse(s.gate_off)
        self.assertEqual(
            (s.q, s.d, s.disturbance_mrad_s2, s.reference_mrpm), (-90, 5, -3500, 250)
        )
        self.assertEqual(
            [call.args[0] for call in port.write.call_args_list],
            [POLL] * 3 + [b"STOP\n"],
        )

    def test_velocity_limit_and_drive_time_on_wire(self):
        timed = dict(RUN, speed=2500, duration=500)
        self.assertEqual(settings(timed).split()[3:6], ["2500", "480", "500"])
        for bad in ({"goal": -1}, {"goal": 1}, {"duration": -1}):
            with self.assertRaises(ValueError):
                settings(timed | bad)

    def test_current_gain_wire_limits(self):
        for cp, ci in [(10, 0), (100000, 10000)]:
            packet = settings(dict(RUN, current_p=cp, current_i=ci))
            self.assertEqual(packet.split()[6:8], [str(cp), str(ci)])

    def test_asymmetric_pwm_wire_limits(self):
        packet = settings(dict(RUN, q_voltage=9690, d_voltage=9690))
        self.assertEqual(packet.split()[4:9:4], ["9690", "9690"])
        for axis in ("q_voltage", "d_voltage"):
            with self.assertRaises(ValueError):
                settings(RUN | {axis: 9691})
        report = DRIVE.replace(b" 438 ", b" 8900 ")
        self.assertEqual(Sample.parse(report).headroom_mv, 8900)
        with self.assertRaises(ValueError):
            Sample.parse(DRIVE.replace(b" 438 ", b" 9691 "))

    def test_invalid_settings_and_inconsistent_gate_or_fault(self):
        for key, value in [
            ("observer", 0),
            ("sustained", 201),
            ("b0", 0),
            ("response", 0),
        ]:
            with self.assertRaises(ValueError):
                settings(RUN | {key: value})
        for line in [
            IDLE[:-5],
            IDLE.replace(b" 1 0 0\n", b" 0 0 0\n"),
            DRIVE[:-2] + b"14",
            DRIVE.replace(b"250 0 0", b"250 1 0"),
        ]:
            with self.assertRaises(ValueError):
                Sample.parse(line)
        fault = DRIVE.replace(b"53001 3", b"53001 5").replace(b"250 0 0", b"250 1 14")
        self.assertEqual(Sample.parse(fault).fault, "Q_RESPONSE")

    def spring(self, **options):
        m = self.motor
        config = dict(RUN, mode=3, duration=2000)
        idle = checked(m, config, Sample.parse(IDLE), mode="impedance", **options)
        m.samples.append(idle)
        self.request(
            "start",
            settings=config,
            identity=m.profile.identity,
            spring={"stiffness": 500, "damping": 80},
        )
        drive = Sample.parse(DRIVE)
        m._supervise(drive)
        m.samples.append(drive)
        return drive

    def test_impedance_formula_is_streamed_from_the_first_drive_report(self):
        m = self.motor
        drive = self.spring(unit="°", expression="5+t")
        self.assertTrue(m.port.write.call_args.args[0].startswith(b"RUN RUST1 50001 3"))
        self.request("keep", run=50001)
        m.port.write.assert_called_with(b"SET 53001 50001 5000 0 500 80 0\n")
        self.request("keep", run=50001)
        self.assertEqual(m.port.write.call_count, 2)
        # The board cannot report a target the server supplies.
        later = replace(drive, tick=drive.tick + 1000)
        m.samples.append(later)
        self.request("keep", run=50001)
        m.port.write.assert_called_with(b"SET 54001 50001 5050 0 500 80 0\n")
        self.assertEqual(m._overlay(later).formula_target, 5050)
        self.assertEqual(m.config["stiffness"], 500)
        self.request("stop")
        self.request("keep", run=50001)
        m.port.write.assert_called_with(b"STOP\n")

    def test_impedance_current_formula_rides_on_the_spring(self):
        self.spring(unit="A", expression="0.1")
        self.request("keep", run=50001)
        self.motor.port.write.assert_called_with(b"SET 53001 50001 0 0 500 80 100\n")

    def test_bad_spring_closes_the_session(self):
        m = self.motor
        config = dict(RUN, mode=3, duration=2000)
        idle = checked(
            m, config, Sample.parse(IDLE), mode="impedance", unit="°", expression="5"
        )
        m.samples.append(idle)
        with self.assertRaisesRegex(ValueError, "damping"):
            self.request(
                "start",
                settings=config,
                identity=m.profile.identity,
                spring={"stiffness": 500, "damping": -1},
            )

    def test_records_of_a_run_are_saved_past_its_end(self):
        m = self.motor
        size = recording.layout().itemsize
        stopped = DRIVE.replace(b"53001 3 0 1", b"53401 5 0 0")
        fault = stopped.replace(b" 0 0\n", b" 1 7\n")
        m.port = board(IDLE, DRIVE, fault, OSError("detached"))
        a, b, c = (bytes([n]) * size for n in range(1, 4))
        # Records left from an earlier session, then two polls of this run.
        # The last reply is split by USB.
        m.port.read.side_effect = [b"\1", c, b"\2", a + b, b"\1", c[:7], c[7:]]
        m.log = Mock()

        def report(sample, _):
            m.recorded = "run" if sample.state == "idle" else m.recorded

        m.log.report.side_effect = report
        m._reader(m.port)
        self.assertEqual(
            [call.args for call in m.log.record.call_args_list],
            [("run", a + b), ("run", c)],
        )
        self.assertEqual(m.error, "detached")

    def test_a_cut_off_record_ends_the_session(self):
        m = self.motor
        m.supervision = m.supervision | {"session_silence_ms": 20}
        m.port = port = board(IDLE)
        port.read.side_effect = lambda size: b"\1" if size == 1 else b""
        m._reader(port)
        self.assertEqual(m.error, "Incomplete USB records")
        port.close.assert_called_once()

    def test_other_firmware_is_not_asked_for_records(self):
        m = self.motor
        m.port = port = board(IDLE, OSError("detached"))
        m.limits_issue = "Built from different limits"
        m._reader(port)
        self.assertEqual(port.write.call_args_list[0].args, (b"READ\n",))
        port.read.assert_not_called()
