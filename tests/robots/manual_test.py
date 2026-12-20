import unittest
from unittest.mock import patch

from robot.robots import arm, leader, manual
from tests.robots.wrist_test import sample


class ManualTest(unittest.TestCase):
    def test_trim_hold_release_reset_and_timeout(self):
        with patch.object(manual.time, "monotonic", return_value=0.0) as now:
            axes = manual.Manual(arm.ROBOT)
            axes.update("ed")
            now.return_value = 0.1
            axes.update("ed")
            axes.update("d")
            now.return_value = 0.2
            axes.update("d")
            axes.update("")
            now.return_value = 10
            values = axes.values()
            self.assertAlmostEqual(values["forearm_roll"], 4)
            self.assertAlmostEqual(values["wrist_deviation"], 7)
            axes.update("w")
            now.return_value = 30
            self.assertEqual(axes.values()["splay"], -1)
            axes.update("w")
            self.assertEqual(axes.values()["splay"], -2)
            axes.update("0")
            self.assertFalse(any(axes.values().values()))
            for invalid in ("x", None, ["q"]):
                with self.assertRaises(ValueError):
                    axes.update(invalid)

    def test_terminal_steps_and_trigger_are_independent(self):
        axes = manual.Manual(arm.ROBOT)
        for key in "rrgs":
            axes.update(key, pulse=True)
        pose = sample(0, 0)
        goal = leader.arm_targets(arm.ROBOT, pose, trims=axes.values())
        self.assertEqual(
            [goal[k + ".pos"] for k in ("thumb", "pair", "splay")], [23, 26, 10]
        )
        pose["gripper"] *= 2
        goal = leader.arm_targets(arm.ROBOT, pose, trims=axes.values())
        self.assertEqual(
            [goal[k + ".pos"] for k in ("thumb", "pair", "splay")], [48, 50, 18]
        )
