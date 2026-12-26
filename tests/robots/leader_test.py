import contextlib
import io
import json
import math
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from lerobot.motors import MotorCalibration

from robot import main
from robot.control.settings import Settings
from robot.robots import arm, leader, so100, so101


def sample(delta: int = 0) -> dict[str, int]:
    return {name: 2047 + delta for name in so101.LIKE_ARM} | {"gripper": 1500}


def calibration() -> dict[str, MotorCalibration]:
    return {
        name: MotorCalibration(
            id=i, drive_mode=0, homing_offset=123, range_min=1000, range_max=3000
        )
        for i, name in enumerate(sample(), 1)
    }


class LeaderTest(unittest.TestCase):
    def test_leader_port_survives_replug_without_follower(self):
        with tempfile.TemporaryDirectory() as tmp:
            config = Path(tmp) / "ports.json"
            config.write_text(json.dumps({"leader": "a", "follower": "b"}))
            with (
                mock.patch.object(so100, "CONFIG", config),
                mock.patch.object(so100, "usb_ports") as ports,
            ):
                ports.return_value = {"a": "/dev/usb1"}
                self.assertEqual(leader.leader_port(None), "/dev/usb1")
                ports.return_value = {"a": "/dev/usb0"}
                self.assertEqual(leader.leader_port(None), "/dev/usb0")
                ports.return_value = {"b": "/dev/usb1"}
                with self.assertRaisesRegex(SystemExit, "not connected"):
                    leader.leader_port(None)
                config.unlink()
                with self.assertRaisesRegex(SystemExit, "lerobot-find-port"):
                    leader.leader_port(None)
                self.assertEqual(leader.leader_port("/dev/explicit"), "/dev/explicit")

    def test_homed_counts_ignore_travel_midpoints_and_respect_drive_mode(self):
        cal = calibration()
        cal["shoulder_pan"].drive_mode = cal["gripper"].drive_mode = 1
        pose = leader.leader_pose(sample(512), cal)
        self.assertAlmostEqual(pose["shoulder_pan"], -512 * math.tau / 4095)
        self.assertAlmostEqual(pose["shoulder_lift"], 512 * math.tau / 4095)
        self.assertAlmostEqual(pose["gripper"], 0.75 * so101.TRIGGER_OPEN)
        with self.assertRaises(ValueError):
            leader.leader_pose(sample() | {"wrist_roll": float("nan")}, cal)
        cal["gripper"].range_min = cal["gripper"].range_max
        with self.assertRaises(ValueError):
            leader.leader_pose(sample(), cal)

    def test_roll_independent_of_pan(self):
        pose = leader.leader_pose(sample(), calibration())
        for pan in (-130, -90, -37, 0, 45, 90, 110):
            pose["shoulder_pan"] = -math.radians(pan)
            goals = leader.arm_targets(arm.ROBOT, pose)
            self.assertAlmostEqual(goals["shoulder_pan.pos"], pan)
            self.assertAlmostEqual(
                goals["forearm_roll.pos"], 0 if arm.ARM.integrated else 76
            )

    def test_calibration_pose_and_arm_stops(self):
        pose = leader.leader_pose(sample(), calibration())
        goals = leader.arm_targets(arm.ROBOT, pose)
        for name, expected in {
            "shoulder_pan": 0,
            "shoulder_lift": 76.03,
            "elbow_flex": 73.83,
            "forearm_roll": 0 if arm.ARM.integrated else 76,
            "wrist_flex": -2.21,
            "wrist_deviation": 0,
            "thumb": sum(
                v * w
                for v, w in zip(
                    arm.installed.limits(arm.ARM), (0.75, 0.25), strict=True
                )
            )
            if arm.ARM.integrated
            else 0,
        }.items():
            self.assertAlmostEqual(goals[f"{name}.pos"], expected, delta=0.02)
        for sign in (-1, 1):
            raw = sample(sign * 2047) | {"gripper": 2047 + sign * 2047}
            pose = leader.leader_pose(raw, calibration())
            got = leader.arm_targets(arm.ROBOT, pose)
            self.assertEqual(got["shoulder_pan.pos"], -sign * 144)
            self.assertEqual(got["shoulder_lift.pos"], -26 if sign > 0 else 105)
            self.assertEqual(
                got["elbow_flex.pos"], arm.CUSHIONS[2].commands[0] if sign < 0 else 69
            )
            self.assertEqual(got["wrist_flex.pos"], -sign * arm.ARM.tripod.tilt)
            self.assertEqual(
                got["thumb.pos"],
                arm.ROBOT.joints[arm.ROBOT.index["thumb"]].range[int(sign > 0)],
            )

    def test_tripod_trigger_drives_curl_and_splay(self):
        robot = arm.ROBOT
        targets = leader.LeaderTargets(robot, mock.Mock())
        bus = robot.sim(robot, targets=targets, solver="kinematic")
        targets.leader.calibration = calibration()
        for fraction, root, splay in (
            (1, 50, 18),
            (0.75, 25, 9),
            (0.5, 0, 0),
            (0.375, 0, 9),
            (0.25, 0, 18),
            (0.125, -28.125, 18),
            (0, -45, 18),
            (0.5, 0, 0),
        ):
            targets.leader.bus.sync_read.return_value = sample() | {
                "gripper": int(1000 + 2000 * fraction)
            }
            _, goal = bus.read()
            bus.send(goal)
            bus.step()
            actual = bus.positions()
            if arm.ARM.integrated:
                lo, hi = arm.installed.limits(arm.ARM)
                root = lo + (hi - lo) * fraction
                self.assertNotIn("splay.pos", actual)
            else:
                self.assertAlmostEqual(actual["splay.pos"], splay, places=4)
            for digit in ("thumb", "pair"):
                self.assertAlmostEqual(actual[f"{digit}.pos"], root, places=4)

    def test_tripod_roll_and_wrist_limits(self):
        pose = leader.leader_pose(sample(), calibration())
        for roll in (-120, -35, 0, 40, 120):
            pose["wrist_roll"] = so101.LIKE_ARM["wrist_roll"][1] - math.radians(roll)
            pose["wrist_flex"] = -so101.LOWER - math.radians(roll)
            goal = leader.arm_targets(arm.ROBOT, pose)
            self.assertAlmostEqual(
                goal["forearm_roll.pos"],
                0 if arm.ARM.integrated else max(-76, min(76, roll)),
            )
            self.assertAlmostEqual(
                goal["wrist_flex.pos"],
                max(-arm.ARM.tripod.tilt, min(arm.ARM.tripod.tilt, roll)),
            )
            self.assertEqual(goal["wrist_deviation.pos"], 0)

    def test_separate_tripod_option_removed(self):
        with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
            main.loop_args("sim", ["--robot", "tripod"])

    def test_cli_leader_defaults(self):
        self.assertTrue(main.loop_args("sim", []).leader)
        self.assertFalse(main.loop_args("sim", ["--robot", "so100"]).leader)
        for extra in ([], ["--play"], ["--leader"]):
            self.assertTrue(main.loop_args("sim", ["--robot", "arm", *extra]).leader)
        self.assertFalse(
            main.loop_args("sim", ["--robot", "arm", "--no-leader"]).leader
        )
        # Ten 2 ms physics steps per cycle; teleop keeps its 60 Hz.
        self.assertEqual(main.loop_args("sim", ["--robot", "arm"]).fps, 50)
        self.assertEqual(main.loop_args("teleop", []).fps, 60)
        with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
            main.loop_args("sim", ["--robot", "so100", "--leader"])

    def test_sweep_rejects_leader_options(self):
        for extra in (
            ["--leader"],
            ["--cartesian"],
            ["--leader-port", "test"],
            ["--leader-id", "bench"],
        ):
            with (
                self.subTest(extra=extra),
                contextlib.redirect_stderr(io.StringIO()),
                self.assertRaises(SystemExit),
            ):
                main.loop_args("sim", ["--robot", "arm", "--no-leader", *extra])

    def test_missing_leader_suggests_sweep(self):
        with (
            mock.patch.object(
                leader, "leader_port", side_effect=SystemExit("No saved leader.")
            ),
            self.assertRaisesRegex(SystemExit, r"No saved leader.\n.*--no-leader"),
        ):
            main.sim(main.loop_args("sim", ["--robot", "arm"]))

    @mock.patch.object(leader, "SO101Leader")
    def test_leader_runs_the_robots_solver_unless_one_is_given(self, create):
        for extra, solver in (([], "lox"), (["--solver", "kinematic"], "kinematic")):
            args = main.loop_args(
                "sim", ["--robot", "arm", "--leader-port", "test", "--no-rerun", *extra]
            )
            sim = mock.Mock()
            robot = mock.Mock(sim=sim, solver="lox", joints=arm.ROBOT.joints)
            with (
                mock.patch.object(main.robots, "load", return_value=robot),
                mock.patch.object(main, "control_loop"),
                contextlib.redirect_stdout(io.StringIO()),
            ):
                main.sim(args)
            self.assertEqual(sim.call_args.kwargs["solver"], solver)

    @mock.patch.object(leader, "SO101Leader")
    def test_rejects_missing_or_stale_calibration(self, create):
        dev = create.return_value
        dev.calibration = {}
        with (
            self.assertRaisesRegex(SystemExit, "lerobot-calibrate"),
            leader.so101_targets(arm.ROBOT, "test", None),
        ):
            self.fail()
        dev.bus.connect.assert_not_called()
        dev.calibration = {"saved": True}
        dev.is_calibrated = False
        with (
            self.assertRaisesRegex(SystemExit, "mismatch"),
            leader.so101_targets(arm.ROBOT, "test", None),
        ):
            self.fail()
        dev.bus.write_calibration.assert_not_called()
        dev.disable_torque.assert_not_called()
        dev.bus.disconnect.assert_called_once_with(disable_torque=False)

    @mock.patch.object(leader, "SO101Leader")
    def test_play_draws_same_usb_sample_before_arm_limits(self, create):
        args = main.loop_args(
            "sim",
            [
                "--robot",
                "arm",
                "--play",
                "--leader-port",
                "test",
                "--solver",
                "kinematic",
            ],
        )
        dev = create.return_value
        dev.calibration = calibration()
        # -88 degrees on the SO-101 would ask for 164 degrees of lift.
        dev.bus.sync_read.return_value = sample() | {"shoulder_lift": 1047}

        def loop(bus, read, send, args, show, configure_overlays):
            configure_overlays(Settings(60, 95, None, tip_trail=True, fade_time=2.5))
            self.assertTrue(bus.overlays.tip_trail)
            self.assertEqual(bus.leader_view.handle.trail.seconds, 2.5)
            bus.leader_view.prepare()
            bus.leader_view.download.join()
            current, goal = read()
            twin = bus.leader_view.twin
            if twin is None:
                self.skipTest("no SO-101 model")
            self.assertNotEqual(current["shoulder_lift.pos"], goal["shoulder_lift.pos"])
            self.assertEqual(goal["shoulder_lift.pos"], 105)
            q = twin.state.joint_q.numpy()
            self.assertAlmostEqual(
                q[twin.joints["shoulder_lift"][0]], -1000 * math.tau / 4095, places=5
            )
            self.assertAlmostEqual(
                q[twin.joints["gripper"][0]], 0.25 * so101.TRIGGER_OPEN, places=5
            )
            dev.bus.sync_read.assert_called_once()

        with (
            mock.patch.object(main, "control_loop", loop),
            mock.patch.object(main, "open_viewer"),
            mock.patch("robot.play.playground.rr.log"),
        ):
            main.sim(args)

    @mock.patch.object(leader, "SO101Leader")
    def test_usb_input_poses_the_arm_and_releases_on_read_failure(self, create):
        args = main.loop_args(
            "sim",
            [
                "--robot",
                "arm",
                "--leader-port",
                "test",
                "--leader-id",
                "desk",
                "--no-rerun",
                "--solver",
                "kinematic",
            ],
        )
        dev = create.return_value
        dev.calibration = calibration()
        dev.config.num_read_retries = 2
        dev.bus.sync_read.side_effect = [
            sample(),
            sample(100),
            ConnectionError("unplugged"),
        ]

        def loop(bus, read, send, args, show, configure_overlays):
            configure_overlays(Settings(60, 95, None, reach_line=True))
            self.assertTrue(bus.overlays.reach_line)
            self.assertTrue(bus.kinematic)  # as asked: no physics in this test
            _, target = read()
            self.assertAlmostEqual(target["elbow_flex.pos"], 73.83, delta=0.02)
            _, target = read()
            send(target)
            self.assertAlmostEqual(target["elbow_flex.pos"], 82.62, delta=0.02)
            bus.pose()  # the next read draws the goal, no physics in between
            self.assertAlmostEqual(
                bus.positions()["elbow_flex.pos"], target["elbow_flex.pos"], places=3
            )
            self.assertLess(bus.positions()["shoulder_pan.pos"], 0)
            self.assertAlmostEqual(
                bus.positions()["forearm_roll.pos"], target["forearm_roll.pos"]
            )
            read()

        with (
            mock.patch.object(main, "control_loop", loop),
            mock.patch.object(so100, "SO100Follower") as follower,
        ):
            with self.assertRaisesRegex(ConnectionError, "unplugged"):
                main.sim(args)
            follower.assert_not_called()
        config = create.call_args.args[0]
        self.assertEqual(
            (config.id, config.port, config.use_degrees), ("desk", "test", False)
        )
        dev.bus.sync_read.assert_called_with(
            "Present_Position", normalize=False, num_retry=2
        )
        dev.bus.connect.assert_called_once()
        dev.disable_torque.assert_called_once()
        dev.bus.disconnect.assert_called_once_with(disable_torque=False)
