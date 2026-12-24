"""Checked-interval teaching, physical limits and synthetic oscillation replay."""

import math
import unittest
from dataclasses import asdict, replace

from robot.dashboard import motor, motor_model, motor_schema
from tests.dashboard.motor_model_test import IDLE
from tests.dashboard.rust_motor_test import RUN

SETTINGS = RUN | {"mode": 6, "goal": 0, "travel": 130000, "b0": 20000, "ramp": 60000}
MARKS = {
    "a": 0,
    "b": 32768,
    "run": IDLE.run,
    "period": 3000,
    "second_period": 5000,
    "profile": "sine",
}


def cycles(periods):
    t = 0
    for period in periods:
        omega = math.tau / period
        for i in range(50 * period):
            phase = i * omega / 50
            angle = 1 - math.cos(phase)
            speed = omega * math.sin(phase)
            accel = omega**2 * math.cos(phase)
            current = (
                1000 * accel / 125
                + 10 * speed
                + math.copysign(30, speed)
                - 60 * math.sin(angle - 0.7)
                + 4
            )
            yield replace(
                IDLE,
                run=IDLE.tick,
                state="drive",
                gate_off=False,
                ready=0,
                teach=None,
                tick=(2**32 - 50000 + 400 * t) % 2**32,
                position=round(math.degrees(angle) * 1000),
                speed=round(speed * 30000 / math.pi),
                q=round(current),
                headroom_mv=600,
                disturbance_mrad_s2=round(1000 * accel - 200 * current),
            )
            t += 1


class OscillationTest(unittest.TestCase):
    def setUp(self):
        self.schema = motor_schema.load()

    def test_endpoints_profiles_and_limits(self):
        for end, span, profile, period in [
            (0, 90000, "sine", 3000),
            (32768, -90000, "constant", -3000),
        ]:
            config, packet = motor.oscillation(
                self.schema,
                SETTINGS,
                MARKS | {"profile": profile},
                replace(IDLE, teach=end),
            )
            self.assertEqual(config["goal"], span)
            self.assertTrue(packet.endswith(f" {period} 5000 {end}"))
        for change in [
            {"a": None},
            {"b": 0},
            {"run": -1},
            {"period": 500},
            {"second_period": 600},
            {"profile": "other"},
        ]:
            with self.assertRaises(ValueError):
                motor.oscillation(self.schema, SETTINGS, MARKS | change, IDLE)
        for change in [{"teach": None}, {"teach": 37}, {"gate_off": False}]:
            with self.assertRaises(ValueError):
                motor.oscillation(self.schema, SETTINGS, MARKS, replace(IDLE, **change))
        for change in [
            {"travel": 90000},
            {"speed": 1000},
            {"ramp": 1000},
            {"b0": 100},
        ]:
            with self.assertRaises(ValueError):
                motor.oscillation(self.schema, SETTINGS | change, MARKS, IDLE)
        with self.assertRaises(ValueError):
            motor.settings(SETTINGS, self.schema)

    def test_learning_and_replay(self):
        settings = SETTINGS | {
            "b0": 5000,
            "period": 3000,
            "second_period": 5000,
            "profile": "sine",
        }
        model = motor_model.RodModel(self.schema, 50, 600, IDLE.tick, settings)
        samples = list(cycles([3, 5] * 6))
        for sample in samples:
            model.update(sample)
        model.update(replace(IDLE, run=IDLE.tick))
        ekf = model.result["ekf"]
        self.assertFalse(ekf["warning"])
        trace = ekf["trace"]
        self.assertAlmostEqual(trace[-1][1], 125, delta=2)
        self.assertLess(trace[-1][2], 125)
        self.assertGreater(trace[-1][3], 125)
        self.assertLess(trace[-1][3] - trace[-1][2], trace[5][3] - trace[5][2])
        run = {
            "settings": settings,
            "outcome": "Idle",
            "run": IDLE.tick,
            "poll_hz": 50,
            "gap_ticks": 600,
            "samples": list(map(asdict, samples)),
        }
        self.assertEqual(motor_model.replay(run, self.schema)["ekf"], ekf)

    def test_single_frequency_and_limited_samples(self):
        settings = SETTINGS | {"period": 3000, "second_period": 0, "profile": "sine"}
        model = motor_model.RodModel(self.schema, 50, 600, IDLE.tick, settings)
        for s in cycles([3] * 4):
            model.update(replace(s, constraints=1))
        self.assertEqual(model.result["ekf"]["windows"], 0)
        model = motor_model.RodModel(self.schema, 50, 600, IDLE.tick, settings)
        for s in cycles([3] * 4):
            model.update(s)
        self.assertIn("gravity", model.result["ekf"]["warning"].lower())
