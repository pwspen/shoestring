"""Gravity estimation and fresh-hold position move with simulated telemetry."""

import math
import random
import time
import unittest
from dataclasses import asdict, replace
from unittest.mock import Mock

from robot.dashboard import gravity, motor
from robot.rust_report import Sample
from tests.dashboard.rust_motor_test import IDLE, RUN

START = Sample.parse(IDLE)
GOAL = 10000
SWEEP = dict(RUN, goal=GOAL, ms=120000)


def turns(goal=GOAL, up=28, amplitude=42, observer_error=0):
    rng = random.Random(91)
    n = math.ceil(3.2 * 3000000 / abs(goal)) + 25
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
            data[:350],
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

    def test_sweep_time_limit(self):
        gravity.Sweep(1, dict(SWEEP, ms=15000))
        for ms in (0, 99, 120001):
            with self.assertRaises(ValueError):
                gravity.Sweep(1, dict(SWEEP, ms=ms))

    def sweep(self):
        m = motor.Motor()
        self.addCleanup(m.close)
        m.port = Mock()
        m.port.write.side_effect = len
        m.token = "test"
        m.seq = 0
        m.samples.append(START)
        m.received = time.monotonic()
        m.request(
            {
                "token": "test",
                "action": "start",
                "seq": 1,
                "tick": START.tick,
                "settings": SWEEP,
                "gravity": "sweep",
                "stream": True,
            }
        )
        for s in turns():
            m.echo = s.tick
            m._supervise(s)
            m.samples.append(s)
            if m.run is None:
                break
        self.assertGreater(m.sweep.progress, 1080000)
        m.port.write.assert_called_with(b"STOP\n")
        self.assertFalse(m.sweep.result)
        idle = replace(START, run=START.tick, tick=s.tick + 800, position=340000)
        m._supervise(idle)
        m.samples.append(idle)
        self.assertAlmostEqual(m.sweep.status(idle)["move"], 48000, delta=2000)
        self.assertEqual(m.port.write.call_count, 2)
        return m

    def test_point_after_coast_and_stationary_hold(self):
        m = self.sweep()
        coast = replace(m.samples[-1], tick=m.samples[-1].tick + 24000, position=5000)
        m.samples.append(coast)
        m.received = time.monotonic()
        move = m.sweep.status(coast)["move"]
        self.assertAlmostEqual(move, 23000, delta=2000)
        config = dict(RUN, mode=2, goal=move, travel=90000)
        m.request(
            {
                "token": "test",
                "action": "start",
                "seq": 2,
                "tick": coast.tick,
                "settings": config,
                "gravity": "up",
                "reference": START.tick,
                "stream": True,
            }
        )
        m.port.write.assert_called_with(
            f"RUN RUST1 {coast.tick} {motor.settings(config)}\n".encode()
        )
        self.assertIsNone(m.sweep)

    def test_wrong_angle_and_session_rejected(self):
        for offset, reference in [(1000, START.tick), (0, 0)]:
            m = self.sweep()
            s = m.samples[-1]
            move = m.sweep.status(s)["move"]
            m.received = time.monotonic()
            with self.assertRaises(ValueError):
                m.request(
                    {
                        "token": "test",
                        "action": "start",
                        "seq": 2,
                        "tick": s.tick,
                        "settings": dict(RUN, mode=2, goal=move + offset, travel=90000),
                        "gravity": "up",
                        "reference": reference,
                        "stream": True,
                    }
                )
            self.assertIsNone(m.sweep)
