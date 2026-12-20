import unittest
from unittest.mock import patch

from robot.robots import arm, hand_demo, manual


class HandDemoTest(unittest.TestCase):
    def setUp(self):
        self.clock = self.enterContext(
            patch.object(manual.time, "monotonic", return_value=0.0)
        )
        self.axes = manual.Manual(arm.ROBOT)
        self.base = self.axes.goal.copy()
        self.initial = self.pose(0)

    def pose(self, seconds):
        self.clock.return_value = seconds
        self.axes.values(self.base)
        return tuple(self.axes.goal[name + ".pos"] for name in hand_demo.JOINTS)

    def test_enters_from_current_pose_and_repeats_every_five_seconds(self):
        self.axes.update("", speed=0, hand_demo_enabled=True)
        self.assertEqual(self.pose(0), self.initial)
        for cycle in (0, 5, 10):
            for t, expected in (
                (0.9, (-45, -45, 18)),
                (1.75, (50, 50, 18)),
                (2.05, (50, 50, 0)),
                (2.6, (50, 50, 18)),
                (2.9, (0, 50, 18)),
                (3.5, (0, 50, 18)),
                (4.1, (50, 0, 18)),
                (4.7, (50, 0, 18)),
                (5, (50, 50, 18)),
            ):
                with self.subTest(time=t + cycle):
                    for angle, goal in zip(self.pose(t + cycle), expected, strict=True):
                        self.assertAlmostEqual(angle, goal)

    def test_spread_before_inward_curl_and_no_jump_on_release(self):
        self.axes.update("", hand_demo_enabled=True)
        for i in range(601):
            thumb, pair, splay = self.pose(i / 100)
            if min(thumb, pair) < 0:
                self.assertEqual(splay, 18)
        self.axes.update("", hand_demo_enabled=False)
        self.assertEqual(self.pose(8), (thumb, pair, splay))
        self.assertIsNone(self.axes.demo_phase)

    def test_only_hand_controls_interrupt_demo(self):
        self.axes.update("", bounce={"thumb": True, "forearm_roll": True})
        self.axes.update("", hand_demo_enabled=True)
        self.axes.update("l", angles={"wrist_flex": 10})
        self.pose(0.9)
        self.assertEqual(self.axes.bouncing, ["forearm_roll"])
        self.assertEqual(self.axes.demo_phase, "Fist")
        self.axes.update("s")
        self.pose(1)
        self.assertIsNone(self.axes.demo_phase)
        self.axes.update("", hand_demo_enabled=True)
        self.axes.update("", angles={"thumb": 23})
        self.assertEqual(self.pose(2)[0], 23)
        self.assertIsNone(self.axes.demo_phase)
        self.axes.update("", hand_demo_enabled=True)
        self.axes.update("", bounce={"pair": True})
        self.pose(3)
        self.assertIsNone(self.axes.demo_phase)
        self.assertIn("pair", self.axes.bouncing)
        self.axes.update("", hand_demo_enabled=True)
        self.axes.update("0")
        self.assertEqual(self.pose(4), self.initial)
        self.assertIsNone(self.axes.demo_phase)
        self.assertFalse(self.axes.bouncing)

    def test_invalid_demo_requests(self):
        for value in (0, 1, "false", {}):
            with self.assertRaises(ValueError):
                self.axes.update("", hand_demo_enabled=value)
