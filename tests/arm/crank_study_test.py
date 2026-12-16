"""Sizing alternatives must stay separate from the specified rear assembly."""

import unittest
from dataclasses import replace

from robot.arm import balance, crank_study, rear, spec


class CrankStudyTest(unittest.TestCase):
    def test_radius_conflict_and_preload(self):
        arm = rear.layout(spec.load())
        original = balance.slides(arm)
        variants = dict(crank_study.variants(arm))
        longer = variants["Longer eye"]
        self.assertGreater(crank_study.trial(longer).eye_gap_mm, 5)
        # The taller fork used a steeper spring eye which fouled the rod.
        interference = crank_study.trial(
            replace(longer, arm=replace(longer.arm, anchor_angle=46.38))
        )
        self.assertLess(interference.eye_gap_mm, 0)
        self.assertIsNone(interference.areas)
        new = original[1]
        old = balance.slides(variants["Previous"])[1]
        self.assertGreater(new.spring.rate, old.spring.rate)
        self.assertLess(
            new.pull(0, new.limits[0]).torque, old.pull(0, old.limits[0]).torque
        )
        self.assertGreater(
            new.pull(0, new.limits[1]).torque, old.pull(0, old.limits[1]).torque
        )
        self.assertEqual(balance.slides(arm), original)
