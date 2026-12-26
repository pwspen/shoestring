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

    def test_bounce_uses_quarter_speed_and_reverses_at_both_stops(self):
        source = leader.LeaderTargets(arm.ROBOT, None)
        pose = sample(0, 0)
        with patch.object(source, "read_pose", return_value=pose):
            source.manual.update("", angles={"shoulder_pan": 130})
            initial = source(0)
            speed = arm.trim_rates(initial)["shoulder_pan"] / 4
            source.manual.update("", speed=0.25, bounce={"shoulder_pan": True})
            self.clock.return_value = 0.02
            self.assertAlmostEqual(source(0)["shoulder_pan.pos"], 130 + speed * 0.02)
            self.clock.return_value = 0.05
            self.assertEqual(source(0)["shoulder_pan.pos"], 144)
            self.clock.return_value = 0.1
            self.assertAlmostEqual(source(0)["shoulder_pan.pos"], 144 - speed * 0.05)
            self.clock.return_value = 1.1
            self.assertEqual(source(0)["shoulder_pan.pos"], -144)
            self.clock.return_value = 1.2
            self.assertAlmostEqual(source(0)["shoulder_pan.pos"], -144 + speed * 0.1)

    def test_bounce_tracks_slider_changes_between_ticks_and_resumes_at_max(self):
        base = self.axes.goal.copy()
        rate = arm.trim_rates(base)["forearm_roll"]
        self.axes.update("", speed=0.5, bounce={"forearm_roll": True})
        self.clock.return_value = 0.1
        self.axes.update("", speed=0)
        self.clock.return_value = 0.2
        self.axes.values(base)
        self.assertAlmostEqual(self.axes.goal["forearm_roll.pos"], rate * 0.05)
        self.clock.return_value = 2
        self.axes.values(base)
        self.assertAlmostEqual(self.axes.goal["forearm_roll.pos"], rate * 0.05)
        self.assertEqual(self.axes.bouncing, ["forearm_roll"])
        self.axes.update("", speed=1)
        self.clock.return_value = 2.1
        self.axes.values(base)
        self.assertAlmostEqual(self.axes.goal["forearm_roll.pos"], rate * 0.15)

    def test_bounce_overrides_moving_leader_until_released(self):
        source = leader.LeaderTargets(arm.ROBOT, None)
        pose = sample(0, 0)
        with patch.object(source, "read_pose", return_value=pose):
            initial = source(0)
            speed = arm.trim_rates(initial)["wrist_flex"]
            source.manual.update("", bounce={"wrist_flex": True, "thumb": True})
            pose.update(sample(10, 0))
            self.clock.return_value = 0.1
            self.assertAlmostEqual(source(0)["wrist_flex.pos"], speed * 0.1)
            source.manual.update("", bounce={"wrist_flex": False})
            self.clock.return_value = 0.2
            pose.update(sample(15, 0))
            self.assertAlmostEqual(source(0)["wrist_flex.pos"], speed * 0.1 + 5)
            self.assertEqual(source.manual.bouncing, ["thumb"])

    def test_bounce_reverses_at_partial_finger_range_and_yields_to_controls(self):
        source = leader.LeaderTargets(arm.ROBOT, None)
        with patch.object(source, "read_pose", return_value=sample(0, 0)):
            initial = source(0)
            source.manual.update(
                "", bounce={"thumb": True, "pair": True, "shoulder_pan": True}
            )
            self.clock.return_value = 1
            self.assertEqual(source(0)["thumb.pos"], 50)
            self.clock.return_value = 2
            self.assertEqual(
                source(0)["thumb.pos"],
                self.axes.ranges["thumb"][0] if arm.ARM.integrated else 0,
            )
            self.clock.return_value = 2.1
            self.assertGreater(source(0)["thumb.pos"], 0)
            source.manual.update("g", angles={"thumb": 17})
            self.assertEqual(source(0)["thumb.pos"], 17)
            self.assertEqual(source.manual.bouncing, ["shoulder_pan"])
            source.manual.update("0")
            self.clock.return_value = 3
            self.assertEqual(source(0), initial)
            self.assertFalse(source.manual.bouncing)

    @unittest.skipUnless(arm.ARM.split.enabled, "split elbow guide")
    def test_partial_fold_guides_roll_once_and_holds_on_release(self):
        base = self.axes.goal.copy()
        half_fold = sum(arm.ARM.split.guide) / 2
        base.update({"shoulder_lift.pos": 90, "elbow_flex.pos": half_fold})
        self.axes.values(base)
        speed = arm.trim_rates(self.axes.goal)["forearm_roll"] / 4
        self.axes.update("", speed=0.25, bounce={"forearm_roll": True})
        for tick in range(1, 11):
            elapsed = tick / 10
            self.clock.return_value = elapsed
            self.axes.values(base)
            self.assertAlmostEqual(
                self.axes.goal["forearm_roll.pos"], speed * elapsed / 2
            )
        self.axes.update("", bounce={"forearm_roll": False})
        held = self.axes.goal
        self.axes.values(base)
        self.assertEqual(self.axes.goal, held)

    def test_invalid_bounce(self):
        for invalid in ([], {"thumb": 1}, {"pair": "off"}, {"unknown": True}):
            with self.assertRaises(ValueError):
                self.axes.update("", bounce=invalid)

    def test_tap_and_lost_release(self):
        self.axes.update("e")
        self.clock.return_value = 0.002
        self.axes.update("")
        self.assertAlmostEqual(
            self.axes.values()["forearm_roll"],
            0 if arm.ARM.integrated else 0.27,
            places=5,
        )
        self.axes.update("q")
        self.clock.return_value = 10
        stopped = self.axes.values()
        self.assertAlmostEqual(
            stopped["forearm_roll"],
            0 if arm.ARM.integrated else 135 * (0.002 - manual.TIMEOUT),
            places=4,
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
        if arm.ARM.integrated:
            lo, hi = self.axes.ranges["thumb"]
            self.assertAlmostEqual(
                trims["thumb"], max((lo - hi) / 2, -rate * (0.02 + manual.PULSE))
            )
            goal = leader.arm_targets(arm.ROBOT, sample(0, 0), trims=trims)
            self.assertAlmostEqual(goal["thumb.pos"], (lo + hi) / 2 + trims["thumb"])
            self.assertAlmostEqual(goal["pair.pos"], (lo + hi) / 2)
            return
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
        if arm.ARM.integrated:
            for i, name in enumerate(arm.PORTS):
                self.assertAlmostEqual(
                    math.radians(rates[name]) * arm.ARM.ribbed.pitch,
                    arm.HAND_RADII[i] * arm.ARM.motors["sts3215"].speed,
                )
            return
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
