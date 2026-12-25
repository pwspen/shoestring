"""Gravity estimation from constant-speed runs with simulated telemetry."""

import math
import random
import unittest
from dataclasses import asdict, replace

from robot.dashboard import gravity, motor_schema
from robot.rust_report import Sample
from tests.dashboard.rust_motor_test import IDLE, RUN

START = Sample.parse(IDLE)
GOAL = 10000
SWEEP = dict(RUN, goal=GOAL, travel=190000)


def turns(goal=GOAL, up=28, amplitude=42, observer_error=0, rotations=3):
    rng = random.Random(91)
    n = math.ceil((rotations + 0.2) * 3000000 / abs(goal)) + 25
    for k in range(n):
        angle = goal * 6 * k / 50
        x = math.radians(angle / 1000 - up)
        lag = math.radians(goal * 0.006 * 0.047 + observer_error)
        yield replace(
            START,
            tick=(START.tick + k * 400 + 2800) % 2**32,
            run=START.tick,
            position=int(math.fmod(angle, 360000)),
            speed=goal + round(rng.gauss(0, 150)),
            reference_mrpm=goal,
            state="drive",
            gate_off=False,
            ready=False,
            q=round(
                math.copysign(200, goal) - amplitude * math.sin(x) + rng.gauss(0, 6)
            ),
            disturbance_mrad_s2=round(
                -math.copysign(25000, goal)
                + amplitude * 145 * math.sin(x - lag)
                + rng.gauss(0, 90)
            ),
        )


class GravityTest(unittest.TestCase):
    def test_fit_thresholds_and_live_minimum(self):
        schema = motor_schema.load()
        rows = [gravity.row(s) for s in turns(rotations=2)]
        self.assertEqual(gravity.fit(rows, GOAL, schema)["turns"], 2)
        schema["gravity"]["fit"]["min_signal_ma"] = 100
        with self.assertRaisesRegex(ValueError, "Weak"):
            gravity.fit(rows, GOAL, schema)

    def test_one_turn_still_requires_observer_agreement(self):
        samples = list(turns(rotations=1))
        run = {
            "settings": SWEEP,
            "outcome": "Idle",
            "samples": [asdict(s) for s in samples],
        }
        result = gravity.history(run)
        self.assertAlmostEqual(result["Up from start · °"], 28, delta=2)
        self.assertEqual(result["Max phase deviation · °"], "N/A (one turn)")
        with self.assertRaisesRegex(ValueError, "LADRC"):
            gravity.fit(
                [gravity.row(s) for s in turns(rotations=1, observer_error=90)], GOAL
            )
        schema = motor_schema.load()
        schema["gravity"]["fit"]["minimum_turns"] = 2
        with self.assertRaisesRegex(ValueError, "2 complete"):
            gravity.history(run, schema)

    def test_two_turns_still_require_repeatability(self):
        first = list(turns(rotations=2, up=18))
        second = list(turns(rotations=2, up=38))
        samples = first[:325] + second[325:]
        with self.assertRaisesRegex(ValueError, "between turns"):
            gravity.fit([gravity.row(s) for s in samples], GOAL)

    def test_sign_phase_timing_and_wrap(self):
        for speed, up in [(15000, 359.9), (-7000, 185), (2000, 0)]:
            rows = [
                gravity.row(replace(s, tick=(s.tick - 120000) % 2**32))
                for s in turns(speed, up)
            ]
            result = gravity.fit(rows, speed)
            self.assertEqual(result["turns"], 3)
            self.assertLess(abs(gravity.wrap(result["up"] - up * 1000)), 1500)
            self.assertLess(abs(gravity.wrap((result["adrc_up"] - up) * 1000)), 300)
            self.assertAlmostEqual(result["iq_ma"], 42, delta=2)
            self.assertAlmostEqual(result["adrc"], 6.09, delta=0.1)

    def test_uncertain_and_inconsistent(self):
        data = list(turns())
        for samples in (
            data[:324],
            data[:110] + data[140:],
            turns(amplitude=0),
            turns(observer_error=180),
            [replace(s, constraints=1) for s in data],
            [replace(s, speed=-GOAL) for s in data],
            [replace(s, reference_mrpm=0) for s in data],
        ):
            with self.assertRaises(ValueError):
                gravity.fit([gravity.row(s) for s in samples], GOAL)

    def test_historical_fit_has_no_move(self):
        history = {
            "settings": SWEEP,
            "outcome": "Idle",
            "samples": [asdict(s) for s in turns()],
        }
        result = gravity.history(history)
        self.assertAlmostEqual(result["Up from start · °"], 28, delta=2)
        self.assertNotIn("move", result)

    def test_constant_formula_supplies_its_own_speed(self):
        run = {
            "settings": SWEEP | {"goal": 0, "formula": {"expression": "10"}},
            "outcome": "Idle",
            "samples": [asdict(s) for s in turns()],
        }
        self.assertAlmostEqual(gravity.history(run)["Up from start · °"], 28, delta=2)
