"""External guide installation and rolling wrist study."""

import math
import unittest
from dataclasses import replace

import numpy as np

from robot.arm import spec, tripod, wide_wrist
from robot.arm.split import check, pulley, wrist, wrist_study


class SplitWristTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.load(split=True)

    def test_plate_captures_each_inlet(self):
        arm = self.arm
        solids = dict(check.shapes(list(wrist.cartridge(arm))))
        plate = solids["wrist_guide_plate"]
        self.assertEqual(len(plate.decompose()), 1)
        for i in range(3):
            liner = solids[f"wrist_flare{i}"]
            self.assertAlmostEqual((plate ^ liner).volume(), 0)
            # A small rearward displacement of the lip must hit the plate.
            self.assertGreater(
                (plate ^ liner.translate((-arm.tripod.running, 0, 0))).volume(), 0
            )
            wheel = solids[f"wrist_wheel{i}"]
            axle = solids[f"wrist_axle{i}"]
            self.assertGreater(wheel.min_gap(axle, arm.tripod.clearance), 0)
            self.assertNotIn(f"wrist_bar{i}", solids)

    def test_planar_wrap_and_axial_equilibrium(self):
        arm = self.arm
        seen = set()
        for p, d in wide_wrist.poses(arm.wide_wrist, 3):
            path = tripod.route(arm, p, d)
            self.assertGreater(pulley.margin(arm, path), arm.tripod.clearance)
            for i, line in enumerate(path.paths(arm.tripod.cord_bend)):
                np.testing.assert_allclose(line[0], wrist.feeds(arm)[i][1])
                if path.wrap[i] <= 0:
                    continue
                seen.add(i)
                arc = line[-26:-1] - path.centre[i]
                np.testing.assert_allclose(
                    np.linalg.norm(arc, axis=1), arm.split.sheave
                )
                np.testing.assert_allclose(arc[:, 1], 0, atol=1e-12)
                self.assertAlmostEqual(path.enter[i, 1], path.v[i, 1])
        self.assertEqual(seen, {0, 1, 2})

    def test_study_and_keepouts(self):
        arm = self.arm
        screen = wrist_study.Screen(arm, 2)
        trial = next(
            t
            for t in wrist_study.grid()
            if not t.swivel and t.install(arm).split == arm.split
        )
        installed = screen.evaluate(trial)
        self.assertFalse(installed["reject"])
        self.assertAlmostEqual(
            installed["disk"], check.routes(arm, 2)["Minimum torque disk (Nm)"]
        )
        self.assertGreater(installed["disk"], 0.5)
        self.assertTrue(screen.evaluate(replace(trial, pitch=10))["reject"])
        self.assertEqual(
            screen.evaluate(replace(trial, height=-20))["reject"], "anchor"
        )
        path = pulley.route(arm, math.radians(60), 0.1, swivel=True)
        self.assertTrue(any(path.wrap > 0))
        for i in np.flatnonzero(path.wrap):
            self.assertAlmostEqual(path.enter[i] @ path.axis[i], 0)
            self.assertAlmostEqual(path.v[i] @ path.axis[i], 0)
