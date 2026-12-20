import math
import unittest
from unittest.mock import patch

from robot.robots import arm, leader, manual
from tests.robots.wrist_test import sample


class ManualTest(unittest.TestCase):
    def setUp(self):
        self.clock = self.enterContext(
            patch.object(manual.time, "monotonic", return_value=0.0)
        )
        self.axes = manual.Manual(arm.ROBOT)

    def test_continuous_motion_between_reports(self):
        axes = self.axes
        axes.update("edsgfliuo")
        rates = arm.trim_rates(axes.goal)
        self.assertFalse(any(axes.values().values()))
        for t in (0.01, 0.02, 0.03):
            self.clock.return_value = t
            for name, value in axes.values().items():
                self.assertAlmostEqual(value, rates[name] * t)
        axes.update("edsgfliuo", speed=0.5)
        self.clock.return_value = 0.05
        axes.update("edsgfliuo", speed=0)
        self.clock.return_value = 0.1
        axes.update("")
        self.clock.return_value = 1
        for name, value in axes.values().items():
            self.assertAlmostEqual(value, rates[name] * 0.04)
        axes.update("0")
        self.assertFalse(any(axes.values().values()))

    def test_drag_tracks_leader_and_reset_cancels_pending_angles(self):
        source = leader.LeaderTargets(arm.ROBOT, None)
        pose = sample(0, 0)
        with patch.object(source, "read_pose", return_value=pose):
            initial = source(0)
            self.assertEqual(set(source.manual.ranges), set(arm.ROBOT.index))
            angles = {
                "shoulder_pan": 22,
                "shoulder_lift": 60,
                "elbow_flex": 50,
                "wrist_flex": 24,
            }
            source.manual.update("", angles=angles)
            moved = source(1)
            for name, angle in angles.items():
                self.assertAlmostEqual(moved[name + ".pos"], angle)
            pose.update(sample(10, 0))
            self.assertAlmostEqual(source(2)["wrist_flex.pos"], 34)
            source.manual.update("", angles={"shoulder_pan": 10})
            source.manual.update("0")
            pose.update(sample(0, 0))
            self.assertEqual(source(3), initial)

    def test_drag_obeys_stops(self):
        source = leader.LeaderTargets(arm.ROBOT, None)
        with patch.object(source, "read_pose", return_value=sample(0, 0)):
            source.manual.update(
                "",
                angles={"wrist_flex": 80, "wrist_deviation": 30, "shoulder_pan": 200},
            )
            result = source(0)
            self.assertEqual(result["shoulder_pan.pos"], 144)
            self.assertLess(result["wrist_deviation.pos"], 30)
            self.assertEqual(result, arm.limit_targets(result))

    def test_tap_and_lost_release(self):
        self.axes.update("e")
        self.clock.return_value = 0.002
        self.axes.update("")
        self.assertAlmostEqual(self.axes.values()["forearm_roll"], 0.27, places=5)
        self.axes.update("q")
        self.clock.return_value = 10
        stopped = self.axes.values()
        self.assertAlmostEqual(
            stopped["forearm_roll"], 135 * (0.002 - manual.TIMEOUT), places=4
        )
        self.clock.return_value = 11
        self.assertEqual(self.axes.values(), stopped)

    def test_reversing_at_stop_has_no_dead_travel(self):
        self.axes.goal["thumb.pos"] = 50
        self.axes.update("f")
        self.clock.return_value = 0.1
        self.assertEqual(self.axes.values()["thumb"], 0)
        self.axes.update("r")
        self.clock.return_value = 0.11
        self.assertLess(self.axes.values()["thumb"], 0)

    def test_invalid_inputs(self):
        for angles in ([], {"bogus": 0}, {"thumb": True}, {"pair": float("nan")}):
            with self.assertRaises((TypeError, ValueError)):
                self.axes.update("", angles=angles)
        for invalid in ("x", None, ["q"]):
            with self.assertRaises(ValueError):
                self.axes.update(invalid)
        for invalid in (-1, 1.1, float("nan"), True, "1", None):
            with self.assertRaises(ValueError):
                manual.validate_speed(invalid)

    def test_terminal_repeat_extends_hold_and_trigger_is_independent(self):
        self.axes.update("r", pulse=True)
        self.clock.return_value = 0.02
        self.axes.update("r", pulse=True)
        self.clock.return_value = 0.2
        trims = self.axes.values()
        rate = arm.trim_rates(self.axes.goal)["thumb"]
        self.assertAlmostEqual(trims["thumb"], -rate * (0.02 + manual.PULSE))
        pose = sample(0, 0)
        # Half trigger is a centred pinch. The thumb can only curl
        # inward once the pair is fully spread.
        goal = leader.arm_targets(arm.ROBOT, pose, trims=trims)
        self.assertEqual([goal[k + ".pos"] for k in arm.grasp.PORTS], [0, 0, 0])
        pose["gripper"] /= 2
        goal = leader.arm_targets(arm.ROBOT, pose, trims=trims)
        self.assertAlmostEqual(goal["thumb.pos"], trims["thumb"])
        self.assertEqual(goal["pair.pos"], 0)
        self.assertEqual(goal["splay.pos"], 18)
        pose["gripper"] *= 4
        goal = leader.arm_targets(arm.ROBOT, pose, trims=trims)
        self.assertAlmostEqual(goal["thumb.pos"], 50 + trims["thumb"])
        self.assertEqual(goal["pair.pos"], 50)
        self.assertEqual(goal["splay.pos"], 18)

    def test_hand_rates_wind_drums_at_servo_speed(self):
        goal = self.axes.goal
        rates = arm.trim_rates(goal)
        q = [math.radians(goal[k + ".pos"]) for k in arm.grasp.PORTS]
        compliance = arm.tripod.compliance(arm.ARM)
        initial = arm.HAND.command(*q, compliance)
        for i, name in enumerate(arm.grasp.PORTS):
            moved = q.copy()
            moved[i] += math.radians(rates[name]) * 1e-6
            delta = arm.HAND.command(*moved, compliance) - initial
            self.assertAlmostEqual(
                abs(delta[i]) / 1e-6,
                arm.HAND_RADII[i] * arm.ARM.motors["sts3215"].speed,
                places=6,
            )
