"""Sizing alternatives must stay separate from the specified rear assembly."""

import unittest

from robot.arm import balance, crank_study, rear, spec


class CrankStudyTest(unittest.TestCase):
    def test_radius_conflict_and_preload(self):
        arm = rear.layout(spec.load())
        original = balance.slides(arm)
        variants = dict(crank_study.variants(arm))
        interference = crank_study.trial(variants["Longer eye"])
        self.assertLess(interference.eye_gap_mm, 0)
        self.assertIsNone(interference.areas)
        new = balance.slides(variants["Stiffer + longer cable"])[1]
        old = original[1]
        self.assertGreater(new.spring.rate, old.spring.rate)
        self.assertLess(
            new.pull(0, new.limits[0]).torque, old.pull(0, old.limits[0]).torque
        )
        self.assertGreater(
            new.pull(0, new.limits[1]).torque, old.pull(0, old.limits[1]).torque
        )
        self.assertEqual(balance.slides(arm), original)
