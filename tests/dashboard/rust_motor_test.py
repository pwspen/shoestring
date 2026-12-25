"""Firmware fixture through the same browser lease and serial reader as /motor."""

import time
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock

from robot.dashboard import motor_formula, motor_schema
from robot.dashboard.motor import Motor, settings
from robot.rust_report import Sample

IDLE = (
    Path(__file__).resolve().parents[2] / "firmware/rust/tests/rust1.txt"
).read_bytes()
GAIN = motor_schema.load()["modes"]["velocity"]["fixed"]["b0"]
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
    "b0": GAIN,
    "sustained": 100,
}
DRIVE = b"RUST1 53001 3 0 1 16383 6 125 -90 5 -100 1564 6300 50001 0 11 -42 160 180 -3500 438 20 4 250 0 0\n"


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
        self.motor.port = Mock()
        self.motor.port.write.side_effect = len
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
        m.samples.append(replace(Sample.parse(IDLE), speed=-12000))
        self.request("test")
        m.port.write.assert_called_with(b"TEST RUST1 50001\n")
        timed = dict(RUN, duration=2000)
        m.samples.append(checked(m, timed, Sample.parse(IDLE)))
        self.request("start", settings=timed, identity=m.profile.identity)
        m.port.write.assert_called_with(
            f"PATH {m.profile.header} ".encode()
            + b"RUN RUST1 50001 1 0 200 60000 480 2000 550 1150 480 160 180 10000 5968 500 10 %d 100\n"
            % GAIN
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
        config = dict(RUN, duration=2000, b0=GAIN + 1)
        m.samples.append(checked(m, config, Sample.parse(IDLE)))
        with self.assertRaisesRegex(ValueError, "Hardware changed"):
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
            [b"READ\n"] * 3 + [b"STOP\n"],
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
        config = dict(RUN, mode=3, b0=0, duration=2000)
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
        config = dict(RUN, mode=3, b0=0, duration=2000)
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

    def test_probe_download(self):
        m = self.motor
        m.log = Mock()
        m.capture = ("experiment", [])
        m.port.read_until.return_value = b"4294967295 " * 32 + b"\n"
        for _ in range(32):
            m._collect(m.port)
        m.port.write.assert_called_with(b"TRACE 127\n")
        self.assertIsNone(m.capture)
        m.log.capture.assert_called_once_with("experiment", [2**32 - 1] * 4096)
        m.port.read_until.return_value = b"\n"
        m.capture = ("interrupted", [])
        m._collect(m.port)
        self.assertIsNone(m.capture)
        m.log.capture.assert_called_once()

    def test_motion_trace_partial_block_and_older_firmware(self):
        m = self.motor
        m.log = Mock()
        m.capture = ("motion", [], 50001)
        m.port.read_until.side_effect = [b"4294967295 " * 32 + b"\n", b"1 2 \n", b"\n"]
        m._collect(m.port)
        m.port.write.assert_called_with(b"TRACE 50001.1\n")
        m.log.capture.assert_called_once_with("motion", [2**32 - 1] * 32 + [1, 2])
        self.assertIsNone(m.capture)
        m.capture = ("older", [], 50002)
        m._collect(m.port)
        self.assertIsNone(m.capture)
        m.log.capture.assert_called_once()

    def test_playground_start_push_and_stop(self):
        m = self.motor
        m.samples.append(Sample.parse(IDLE))
        values = dict(RUN, mode=2, goal=0, speed=3000, duration=30000)
        self.request("start", settings=values, experiment=0)
        packet = m.port.write.call_args.args[0]
        self.assertTrue(packet.startswith(b"LAB RUST1 50001 2 0 200 3000 "))
        self.assertLess(len(packet), 256)
        self.assertEqual(len(packet.split()), 39)
        self.assertEqual(packet.split()[20], b"0")
        m.samples.append(Sample.parse(DRIVE))
        self.request("keep", run=50001, push={"id": 1, "kind": 1, "strength": -10})
        m.port.write.assert_called_with(b"PUSH 53001 50001 1 1 -10\n")
        self.request("stop")
        m.port.write.assert_called_with(b"STOP\n")
        self.request("keep", run=50001, push={"id": 2, "kind": 2, "strength": 10})
        self.assertEqual(m.port.write.call_count, 3)

    def test_physical_lab_rejects_normal_nonzero_drive(self):
        self.motor.samples.append(Sample.parse(IDLE))
        port = self.motor.port
        with self.assertRaisesRegex(ValueError, "as a formula"):
            self.request("start", settings=RUN | {"goal": 250}, experiment=1)
        self.assertFalse(
            any(args.args[0].startswith(b"LAB") for args in port.write.call_args_list)
        )

    def test_lab_telemetry(self):
        line = (
            DRIVE.rstrip()
            + b" LAB 150 1 -20000 -14000 85 -1 1 2 3 4 5 -1 -2 -3 -4 -5\n"
        )
        lab = Sample.parse(line).lab
        self.assertEqual(lab["estimates"], [1, 2, 3, 4, 5])
        self.assertEqual(lab["speeds"], [-1, -2, -3, -4, -5])
        self.assertEqual(lab["masked"], -14000)
        for bad in (
            line.replace(b"-14000", b"-8000000"),
            line + b" 0",
            line.replace(b"53001 3", b"53001 2"),
        ):
            with self.assertRaises(ValueError):
                Sample.parse(bad)
