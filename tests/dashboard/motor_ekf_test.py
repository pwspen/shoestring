"""Live inertia estimate from repeated position motion, old and new recordings."""

import math
import unittest
from dataclasses import asdict, replace

from robot.dashboard import hardware, motor_model, motor_schema
from tests.dashboard.motor_model_test import IDLE
from tests.dashboard.rust_motor_test import RUN
from tests.dashboard.setups import bare

SETTINGS = RUN | {"mode": 6, "goal": 0, "travel": 130000, "b0": 20000, "ramp": 60000}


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


class GainFilterTest(unittest.TestCase):
    def setUp(self):
        self.schema = motor_schema.load()

    def test_position_formula_converges_without_named_periods(self):
        settings = SETTINGS | {"mode": 2, "b0": 5000}
        model = motor_model.RodModel(self.schema, 50, 600, IDLE.tick, settings)
        for sample in cycles([3, 5] * 6):
            model.update(sample)
        self.assertAlmostEqual(model.result["ekf"]["trace"][-1][1], 125, delta=2)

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
            "hardware": hardware.snapshot(bare()["hardware"]),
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
