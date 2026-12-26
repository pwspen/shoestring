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
        return tuple(
            self.axes.goal[name + ".pos"]
            for name in hand_demo.FINGERS
            if name in self.axes.ranges
        )

    def wrist(self, seconds):
        self.pose(seconds)
        return tuple(self.axes.goal[name + ".pos"] for name in hand_demo.WRIST)

    def test_wrist_traces_one_bounded_oval_per_loop(self):
        self.axes.update("", speed=0, hand_demo_enabled=True)
        for cycle in (0, 5):
            for quarter, (flex, side) in enumerate(
                ((80, 0), (0, -30), (-80, 0), (0, 30)), start=1
            ):
                x, y = self.wrist(cycle + quarter * 1.25)
                self.assertAlmostEqual(x, flex)
                self.assertAlmostEqual(y, side)

    def test_wrist_entry_diagonals_and_release(self):
        self.axes.update("", angles={"wrist_flex": -35, "wrist_deviation": 10})
        previous = self.wrist(0)
        self.axes.update("", hand_demo_enabled=True)
        self.assertEqual(self.wrist(0), previous)
        for i in range(1, 651):
            flex, side = self.wrist(i / 100)
            reach = (abs(flex) / 80) ** 1.3 + (abs(side) / 30) ** 1.3
            self.assertLessEqual(reach, 1 + 1e-9)
            if i >= 75:
                self.assertAlmostEqual(reach, 1)
            self.assertLess(abs(flex - previous[0]), 3)
            self.assertLess(abs(side - previous[1]), 3)
            previous = flex, side
        self.axes.update("", hand_demo_enabled=False)
        self.assertEqual(self.wrist(7), previous)

    def test_enters_from_current_pose_and_repeats_every_five_seconds(self):
        self.axes.update("", speed=0, hand_demo_enabled=True)
        self.assertEqual(self.pose(0), self.initial)
        for cycle in (0, 5, 10):
            if arm.ARM.integrated:
                lo, hi = self.axes.ranges["thumb"]
                for t, expected in (
                    (0.9, (lo, lo)),
                    (1.75, (hi, hi)),
                    (3.2, (lo, hi)),
                    (4.4, (hi, lo)),
                    (5, (hi, hi)),
                ):
                    for angle, goal in zip(self.pose(t + cycle), expected, strict=True):
                        self.assertAlmostEqual(angle, goal)
                continue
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
            pose = self.pose(i / 100)
            if arm.ARM.integrated:
                self.assertEqual(len(pose), 2)
                continue
            thumb, pair, splay = pose
            if min(thumb, pair) < 0:
                self.assertEqual(splay, 18)
        self.axes.update("", hand_demo_enabled=False)
        self.assertEqual(self.pose(8), pose)
        self.assertIsNone(self.axes.demo_phase)

    def test_wrist_controls_interrupt_demo(self):
        for request in (
            {"keys": "a"},
            {"keys": "", "angles": {"wrist_flex": 10}},
            {"keys": "", "bounce": {"wrist_deviation": True}},
        ):
            self.axes.update("", hand_demo_enabled=True)
            self.wrist(self.clock.return_value + 1)
            self.assertIsNotNone(self.axes.demo_phase)
            self.axes.update(**request)
            self.wrist(self.clock.return_value + 0.01)
            self.assertIsNone(self.axes.demo_phase)

    def test_finger_controls_interrupt_demo_but_arm_controls_do_not(self):
        self.axes.update(
            "", bounce={"thumb": True, "wrist_flex": True, "forearm_roll": True}
        )
        self.axes.update("", hand_demo_enabled=True)
        self.axes.update("l", angles={"shoulder_lift": 10})
        self.pose(0.9)
        self.assertEqual(self.axes.bouncing, ["forearm_roll"])
        self.assertEqual(
            self.axes.demo_phase, "Pinch" if arm.ARM.integrated else "Fist"
        )
        self.axes.update("g")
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
