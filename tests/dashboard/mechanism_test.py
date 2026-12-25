"""The always-on pose against an independent two-link simulation."""

import math
import unittest
from dataclasses import replace

import numpy as np
from scipy.integrate import solve_ivp

from robot.dashboard import hardware, motor_schema
from robot.dashboard.mechanism import Mechanism, replay
from robot.rust_report import Sample
from tests.dashboard.rust_motor_test import DRIVE, IDLE
from tests.dashboard.setups import bare

COUNTS = 8 * 16384  # unit: rotor counts per output turn
IDLE = Sample.parse(IDLE)


def reports(angle, seconds, *, hz=50, state="idle"):
    """What the board sends while its shaft follows angle(t)."""
    for i in range(round(seconds * hz) + 1):
        t = i / hz
        speed = (angle(t + 1e-5) - angle(t - 1e-5)) / 2e-5
        yield replace(
            IDLE,
            state=state,
            tick=round(t * 20_000),
            rotor=round(5 - angle(t) / math.tau * COUNTS) % 16384,
            speed=round(speed / math.tau * 60_000),
        )


class MechanismTest(unittest.TestCase):
    def setUp(self):
        self.setup = hardware.snapshot(motor_schema.load()["hardware"])

    def test_upper_link_follows_a_moving_shaft(self):
        def shaft(t):
            return 1.1 * (1 - math.cos(1.9 * t)) + 0.2 * (1 - math.cos(7 * t))

        def rates(t):
            speed = 1.1 * 1.9 * math.sin(1.9 * t) + 0.2 * 7 * math.sin(7 * t)
            accel = 1.1 * 1.9**2 * math.cos(1.9 * t) + 0.2 * 49 * math.cos(7 * t)
            return speed, accel

        model = Mechanism(self.setup)
        _, b, d, _, h = hardware.mechanics("pendulum", self.setup["values"])
        self.assertGreater(model.damping, 0)

        def swing(t, state):
            link, rate = state
            speed, accel = rates(t)
            bend = shaft(t) - link
            pull = b * (math.sin(bend) * speed**2 - math.cos(bend) * accel)
            slow = model.damping * (speed - rate)
            return rate, (pull - h * math.sin(link) + slow) / d

        found = [model.update(s) for s in reports(shaft, 6)]
        t = np.arange(len(found)) / 50
        truth = solve_ivp(swing, (0, 6), [0, 0], t_eval=t, rtol=1e-9, atol=1e-10)
        link = np.array([f["link_mdeg"] for f in found]) / 1000
        want = np.rad2deg(truth.y[0])
        self.assertGreater(np.ptp(want), 60)
        self.assertLess(np.max(np.abs(link - want)), 0.8)
        measured = np.array([f["shaft_mdeg"] for f in found]) / 1000
        self.assertLess(
            np.max(np.abs(measured - np.rad2deg([shaft(x) for x in t]))), 0.01
        )

    def test_a_wrong_start_settles_to_hanging(self):
        model = Mechanism(self.setup)
        model.link = 0.6
        found = [model.update(s) for s in reports(lambda _: 0.0, 30)]
        # The last second still swings, at the size the damping leaves.
        left = 600 * math.exp(-model.damping / (2 * model.d) * 29.5)
        last = max(abs(f["link_mdeg"]) for f in found[-50:]) * math.pi / 180
        self.assertAlmostEqual(last / left, 1, delta=0.1)
        self.assertGreater(max(abs(f["link_mdeg"]) for f in found[50:100]), 15_000)

    def test_shaft_counts_turns_even_across_a_slow_report(self):
        # 300 rpm passes the rotor's own half turn between 50 Hz reports.
        model = Mechanism(hardware.snapshot(bare()["hardware"]))
        for sample in reports(lambda t: -31.4 * t, 1):
            found = model.update(sample)
        self.assertAlmostEqual(found["shaft_mdeg"] / 1000, -1799, delta=1)
        self.assertIsNone(found["link_mdeg"])

    def test_marks_and_the_board_estimate_are_absolute(self):
        model = Mechanism(self.setup)
        model.update(replace(IDLE, tick=0))
        model.mark(math.pi)
        found = model.update(replace(IDLE, tick=400))
        self.assertEqual(
            found,
            {
                "shaft_mdeg": 180_000,
                "link_mdeg": 180_000,
                "pose_marked": True,
                "parts": None,
            },
        )
        drive = replace(Sample.parse(DRIVE), rotor=IDLE.rotor, speed=0, tick=800)
        found = model.update(replace(drive, upper_mdeg=-2500))
        self.assertEqual(found["link_mdeg"], 177_500)
        hanging = Mechanism(self.setup | {"controller": 123})
        hanging.update(replace(IDLE, tick=0))
        current = hanging.update(replace(drive, upper_mdeg=177500, balance_design=123))
        self.assertEqual(current["link_mdeg"], 177500)
        # A latched fault repeats an old clock and must not move anything.
        held = model.update(replace(drive, tick=10, rotor=9000, state="fault"))
        self.assertEqual(held, found)
        model.mark(0.3)
        self.assertEqual((model.shaft, model.link), (0.3, 0.0))

    def test_old_runs_get_a_pose_and_new_ones_keep_theirs(self):
        rows = [vars(s).copy() for s in reports(lambda t: 0.5 * t, 1)]
        run = {"hardware": self.setup, "settings": {"mode": 1}, "samples": rows}
        replay(run)
        self.assertAlmostEqual(rows[-1]["shaft_mdeg"] / 1000, 28.65, delta=0.02)
        self.assertFalse(rows[-1]["pose_marked"])
        rows[0]["shaft_mdeg"] = 7
        replay(run)
        self.assertEqual(rows[0]["shaft_mdeg"], 7)
        # A pose from before the parts were recorded stays as it was.
        for row in rows:
            del row["parts"]
            row["shaft_mdeg"] += 1000
        replay(run)
        self.assertEqual(rows[0]["shaft_mdeg"], 1007)
        self.assertIn("parts", rows[-1])
        blank = {"hardware": None, "settings": {"mode": 1}, "samples": [{}]}
        replay(blank)
        self.assertEqual(blank["samples"], [{}])
