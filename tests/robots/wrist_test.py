import math
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from robot.robots import arm, leader, so101, wrist


def sample(flex, roll):
    pose = dict.fromkeys(so101.LIKE_ARM, 0.0)
    pose["gripper"] = so101.TRIGGER_OPEN / 2
    pose["wrist_flex"] = -so101.LOWER - math.radians(flex)
    pose["wrist_roll"] = so101.LIKE_ARM["wrist_roll"][1] - math.radians(roll)
    return pose


class WristTest(unittest.TestCase):
    def test_decomposition(self):
        for flex in (-96, -90, -50, 0, 23, 89, 90, 92):
            for roll in (-65, 0, 20, 100, 190):
                r, f, d = wrist.solve(sample(flex, roll))
                goal = Rotation.from_euler("YX", [-flex, roll], degrees=True)
                result = Rotation.from_euler("XYZ", [r, -f, d])
                np.testing.assert_allclose(
                    result.as_matrix(), goal.as_matrix(), atol=1e-10
                )

    def test_pure_bend_past_vertical(self):
        for flex in (-96, 92):
            roll, bend, side = wrist.solve(sample(flex, 0))
            self.assertAlmostEqual(roll, 0)
            self.assertAlmostEqual(side, 0)
            self.assertAlmostEqual(bend, math.radians(flex))

    def test_zero_aligned_flex(self):
        for roll in (-80, -20, 0, 65, 180, 200):
            pose = sample(0, roll)
            direct = leader.arm_targets(arm.ROBOT, pose)
            solved = leader.arm_targets(arm.ROBOT, pose, orientation=True)
            for joint, value in direct.items():
                self.assertAlmostEqual(solved[joint], value)

    def test_side_stop_and_trim(self):
        for sign in (-1, 1):
            pose = sample(55, sign * 90)
            goal = leader.arm_targets(arm.ROBOT, pose, orientation=True)
            self.assertAlmostEqual(goal["wrist_deviation.pos"], sign * 30)
            trimmed = leader.arm_targets(
                arm.ROBOT,
                pose,
                orientation=True,
                trims={"wrist_deviation": -sign * 5, "forearm_roll": -sign * 3},
            )
            self.assertAlmostEqual(trimmed["wrist_deviation.pos"], sign * 25)
            self.assertAlmostEqual(
                trimmed["forearm_roll.pos"], 0 if arm.ARM.integrated else sign * 73
            )
