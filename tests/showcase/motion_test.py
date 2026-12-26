import unittest

import numpy as np

from robot.arm import balance
from robot.robots import hand_demo
from robot.robots.arm import ARM, ROBOT
from robot.showcase.motion import DURATION, HIGH, LOW, LOWERED, REACH, RETURN, Routine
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
            for name in (*demo.fingers, *hand_demo.WRIST):
                self.assertAlmostEqual(pose[name + ".pos"], expected[name + ".pos"])

    def test_two_full_rolls_back_and_forth_during_finger_cycle(self):
        turns = []
        for t in np.linspace(REACH, RETURN, 151):
            roll = self.routine(t)["forearm_roll.pos"]
            if abs(roll) >= 45 and (not turns or turns[-1] != np.sign(roll)):
                turns.append(np.sign(roll))
        self.assertEqual(turns, [] if ARM.integrated else [-1, 1, -1, 1, -1])

    @unittest.skipUnless(ARM.split.enabled, "The showcase uses the split model")
    def test_rear_lift_shortens_then_stretches_both_springs(self):
        lift, crank = balance.slides(ARM)

        def lengths(t):
            pose = self.routine(t)
            self.assertLess(pose["shoulder_pan.pos"], -120)
            angle = np.radians(pose["shoulder_lift.pos"])
            fold = np.radians(pose["elbow_flex.pos"])
            return lift.pull(angle).length, crank.pull(angle - fold).length

        short_lift, short_crank = lengths(HIGH)
        for t in (LOW, LOWERED):
            long_lift, long_crank = lengths(t)
            self.assertGreater(long_lift - short_lift, 0.05)
            self.assertGreater(long_crank - short_crank, 0.02)

    def test_complete_commands_and_smooth_loop(self):
        for t in np.arange(0, DURATION, 1 / 30):
            pose = self.routine(t)
            self.assertEqual(pose.keys(), {j + ".pos" for j in self.ranges})
            for name, (lo, hi) in self.ranges.items():
                self.assertLessEqual(lo, pose[name + ".pos"])
                self.assertLessEqual(pose[name + ".pos"], hi)
        self.assertEqual(self.routine(0), self.routine(DURATION))
        np.testing.assert_allclose(camera(0), camera(DURATION))
        # Sample close enough that roll acceleration contributes less than
        # 0.001 degrees/s to the difference between the two velocities.
        delta = 1e-6
        for name, value in self.routine(0).items():
            before = (value - self.routine(-delta)[name]) / delta
            after = (self.routine(delta)[name] - value) / delta
            self.assertAlmostEqual(before, after, delta=0.001)
        self.assertGreater(
            self.routine(delta)["shoulder_pan.pos"], self.routine(0)["shoulder_pan.pos"]
        )
