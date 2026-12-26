"""Printed core and distal assembly must stay registered in CAD and Newton."""

import os
import unittest
from unittest.mock import patch

import numpy as np

from robot.arm import integrated, parts, spec
from robot.arm.split.check import frames


class InstalledTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with patch.dict(os.environ):
            os.environ.pop("ROBOT_SPLIT", None)
            cls.arm = spec.active()
        cls.bodies, cls.axes, cls.base = integrated.assemble(cls.arm)

    def test_printed_core(self):
        items = {s.name: s for solids in self.bodies.values() for s in solids}
        drum = next(s for s in self.bodies["elbow_hub"] if s.name == "drum")
        self.assertAlmostEqual(drum.mass, 0.1994)
        self.assertEqual(len(drum.visual.indices), 89956)
        self.assertAlmostEqual(items["upper_arm_stock"].size[2], 0.2892)
        self.assertAlmostEqual(items["forearm_stock"].size[2], 0.3086)
        self.assertFalse(
            {"split_drum", "closed_strike", "torque_tube", "socket_roll_drum"}
            & items.keys()
        )
        self.assertIn("a010_case", items)
        for body in self.bodies.values():
            mass, _, tensor = parts.mass_properties(body)
            self.assertGreater(mass, 0)
            self.assertGreater(np.linalg.eigvalsh(tensor).min(), 0)

    def test_pivots_and_tendon(self):
        for fold in (0, 90, 180):
            pose = frames(self.arm, self.axes, 0, fold)
            self.assertAlmostEqual(pose["upper_arm"][0][2], 0.132)
            axle, orientation = pose["elbow_hub"]
            for key, expected in (("forearm", 0), ("bank", 0.060), ("carrier", 0.4091)):
                np.testing.assert_allclose(
                    orientation.inv().apply(pose[key][0] - axle),
                    [expected, 0, 0.08305],
                    atol=1e-7,
                )
            cord = integrated.route(self.arm, fold)
            self.assertTrue(np.isfinite(cord).all())
            segments = np.linalg.norm(np.diff(cord, axis=0), axis=1)
            free = np.sqrt(0.4302**2 - 0.02875**2)
            np.testing.assert_allclose(sorted(segments)[-2:], [free, free], atol=1e-6)
