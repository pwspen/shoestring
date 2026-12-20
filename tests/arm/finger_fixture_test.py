"""Independent checks for the isolated joint fixture."""

import unittest
from dataclasses import replace
from math import radians

import numpy as np

from robot.arm import spec
from robot.arm.finger.geometry import Fixture, pose
from robot.arm.finger.mechanics import Route, spring
from robot.arm.finger.screen import cases, loads, measure, springs, sweep
from robot.arm.finger.study import collisions


class FingerFixture(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.load(split=True)
        cls.r = Route(cls.arm)
        cls.fixture = Fixture(cls.r)

    def test_winding(self):
        for distal in (False, True):
            s = spring(self.arm, distal, 2)
            self.assertGreater(s.diameter(0), s.diameter(s.stroke))
            self.assertAlmostEqual(
                s.wound(s.stroke) * s.diameter(s.stroke), s.turns * s.mean
            )
            self.assertLess(s.pack, self.arm.finger_trial.bay)
            self.assertLess(s.stress, spring(self.arm, distal, 1, original=True).stress)
            self.assertAlmostEqual(s.rate, 0.110 if distal else 0.066)
        self.assertTrue(
            all(
                row["spare_mm"] < 0
                for row in springs(self.r)
                if row["layout"] == "single"
            )
        )

    def test_tangents(self):
        r = self.r
        for q, b in cases(r).values():
            path = r.path(q, b)
            length = np.linalg.norm(np.diff(path, axis=0), axis=1).sum()
            self.assertAlmostEqual(length, r.length(q, b), delta=1e-6)
            self.assertAlmostEqual(measure(r, q, b)["travel_mm"], 6 * (q - r.first + b))
            for dq, db in ((0.001, 0), (0, 0.001)):
                shifted = np.linalg.norm(
                    np.diff(r.path(q + dq, b + db), axis=0), axis=1
                ).sum()
                self.assertAlmostEqual((length - shifted) / 0.001, r.r, delta=2e-5)
        self.assertAlmostEqual(
            measure(r, r.last, r.limit)["travel_mm"], 17.802, places=3
        )
        with self.assertRaises(spec.SpecError):
            Route(replace(self.arm, fingers=replace(self.arm.fingers, limit=85)))

    def test_sweep(self):
        count, gaps = sweep(self.r)
        self.assertEqual(count, 96 * 76)
        self.assertGreater(min(gaps.values()), 0)
        tighter = replace(self.arm.finger_trial, guide=(0.012, 0.0045))
        _, bad = sweep(Route(replace(self.arm, finger_trial=tighter)))
        self.assertLess(bad["bend saddle envelopes"], 0)

    def test_stop_engagement(self):
        for distal, lo, hi in (
            (False, self.r.first, self.r.last),
            (True, 0, self.r.limit),
        ):
            stop = dict(self.fixture.fixed(distal))["stop 1"]
            cheek = self.fixture.plate(distal, False)

            def overlap(q, stop=stop, cheek=cheek):
                return (stop ^ pose(cheek, (0, 0), q)).volume() * 1e9

            for q in (lo, (lo + hi) / 2, hi):
                self.assertLess(overlap(q), 0.001)
            for q in (lo - radians(1), hi + radians(1)):
                self.assertGreater(overlap(q), 0.01)

    def test_half_stack_motion(self):
        for distal, angles in (
            (False, [self.r.first, 0, self.r.last]),
            (True, [0, radians(30), self.r.limit]),
        ):
            for angle, parts in self.fixture.hinge_sweep(distal, angles):
                with self.subTest(distal=distal, angle=angle):
                    self.assertEqual(collisions(parts), [])

    def test_fist_solids(self):
        parts = dict(self.fixture.parts(self.r.last, self.r.limit))
        self.assertTrue(
            all(m.volume() > 0 and len(m.decompose()) == 1 for m in parts.values())
        )
        self.assertEqual(collisions(parts), [])
        self.assertTrue(collisions({"a": parts["cord"], "b": parts["cord"]}))

    def test_line_load(self):
        ideal = Route(replace(self.arm, tripod=replace(self.arm.tripod, friction=0)))
        rows = loads(ideal, np.ones(3))
        self.assertAlmostEqual(rows[0]["upstream_N"], 10.5)
        self.assertAlmostEqual(rows[1]["upstream_N"], 11)
        self.assertAlmostEqual(
            rows[-1]["upstream_N"], 2 * (0.033 + 0.11 * self.r.limit) / self.r.r
        )
        sliding = loads(self.r, np.ones(3))
        self.assertGreater(sliding[-1]["upstream_N"], rows[-1]["upstream_N"])
        self.assertLess(sliding[0]["release_margin_N"], rows[0]["release_margin_N"])
