import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from robot import main
from robot.robots import arm, leader, so100


def sample(value: float) -> dict[str, float]:
    return {f"{k}.pos": value for k in leader.DIRECTION} | {"gripper.pos": 50.0}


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

    def test_maps_calibrated_ranges_and_holds_extra_roll(self):
        robot = arm.ROBOT
        self.assertEqual(
            leader.arm_targets(robot, sample(0)),
            {f"{j.name}.pos": j.centre for j in robot.joints},
        )
        for sign in (-1, 1):
            action = sample(sign * 100)
            action["gripper.pos"] = 125 if sign > 0 else -5
            got = leader.arm_targets(robot, action)
            self.assertEqual(
                got,
                {
                    "shoulder_pan.pos": -sign * 170,
                    "shoulder_lift.pos": 30 - sign * 90,
                    "elbow_flex.pos": 95 + sign * 80,
                    "forearm_roll.pos": 0,
                    "wrist_flex.pos": -sign * 82,
                    "wrist_roll.pos": -sign * 165,
                    "gripper.pos": 100 if sign > 0 else 0,
                },
            )
        with self.assertRaises(ValueError):
            leader.arm_targets(robot, sample(float("nan")))

    def test_cli_requires_arm_and_keeps_sweep_by_default(self):
        self.assertFalse(main.loop_args("sim", ["--robot", "arm"]).leader)
        self.assertTrue(main.loop_args("sim", ["--robot", "arm", "--leader"]).leader)
        # Ten 2 ms physics steps per cycle; teleop keeps its 60 Hz.
        self.assertEqual(main.loop_args("sim", ["--robot", "arm"]).fps, 50)
        self.assertEqual(main.loop_args("teleop", []).fps, 60)
        with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
            main.loop_args("sim", ["--leader"])

    @mock.patch.object(leader, "SO101Leader")
    def test_leader_runs_the_robots_solver_unless_one_is_given(self, create):
        create.return_value.get_action.return_value = sample(0)
        for extra, solver in (([], "lox"), (["--solver", "kinematic"], "kinematic")):
            args = main.loop_args(
                "sim", ["--robot", "arm", "--leader-port", "test", "--no-rerun", *extra]
            )
            sim = mock.Mock()
            robot = mock.Mock(sim=sim, solver="lox")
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
        dev.get_action.side_effect = [
            sample(0),
            sample(10),
            ConnectionError("unplugged"),
        ]

        def loop(bus, read, send, args, show=None):
            self.assertTrue(bus.kinematic)  # as asked: no physics in this test
            _, target = read()
            self.assertEqual(target["elbow_flex.pos"], 95)
            _, target = read()
            send(target)
            self.assertEqual(target["elbow_flex.pos"], 103)
            bus.pose()  # the next read draws the goal, no physics in between
            self.assertAlmostEqual(bus.positions()["elbow_flex.pos"], 103, places=3)
            self.assertLess(bus.positions()["shoulder_pan.pos"], 0)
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
        dev.bus.connect.assert_called_once()
        dev.disable_torque.assert_called_once()
        dev.bus.disconnect.assert_called_once_with(disable_torque=False)
