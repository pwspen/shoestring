import unittest

import numpy as np

from robot.robots import hand_demo
from robot.robots.arm import ROBOT
from robot.showcase.motion import DURATION, REACH, RETURN, Routine
from robot.showcase.scene import camera


class MotionTest(unittest.TestCase):
    def setUp(self):
        self.ranges = {j.name: j.range for j in ROBOT.joints}
        self.routine = Routine(self.ranges)

    def test_full_hand_cycle_at_the_lens(self):
        start = self.routine(REACH)
        demo = hand_demo.HandDemo(REACH, start, self.ranges)
        self.assertEqual(RETURN - REACH, hand_demo.PERIOD)
        # Sampling motion backwards must give the same poses as playback.
        for t in np.linspace(RETURN, REACH, 151):
            expected = start.copy()
            demo.apply(expected, t)
            pose = self.routine(t)
            for name in hand_demo.JOINTS:
                self.assertAlmostEqual(pose[name + ".pos"], expected[name + ".pos"])

    def test_complete_commands_and_smooth_loop(self):
        for t in np.arange(0, DURATION, 1 / 30):
            pose = self.routine(t)
            self.assertEqual(pose.keys(), {j + ".pos" for j in self.ranges})
            for name, (lo, hi) in self.ranges.items():
                self.assertLessEqual(lo, pose[name + ".pos"])
                self.assertLessEqual(pose[name + ".pos"], hi)
        self.assertEqual(self.routine(0), self.routine(DURATION))
        np.testing.assert_allclose(camera(0), camera(DURATION))
        delta = 1e-4
        for name, value in self.routine(0).items():
            before = (value - self.routine(-delta)[name]) / delta
            after = (self.routine(delta)[name] - value) / delta
            self.assertAlmostEqual(before, after, delta=0.01)
        self.assertGreater(
            self.routine(delta)["shoulder_pan.pos"], self.routine(0)["shoulder_pan.pos"]
        )
