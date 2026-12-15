# pyright: reportOptionalMemberAccess=false
import unittest
from typing import Any, cast
from unittest import mock

import numpy as np
import rerun as rr

from robot.control.settings import Settings
from robot.robots import so100
from robot.robots.so100 import connect

ROBOT = so100.ROBOT
ZERO = {f"{j.name}.pos": j.centre for j in ROBOT.joints}


class UnitsTest(unittest.TestCase):
    def test_round_trip(self) -> None:
        for joint in ROBOT.joints:
            self.assertAlmostEqual(joint.to_units(joint.to_angle(37.0)), 37.0)

    def test_lerobot_zero_and_directions(self) -> None:
        joints = {joint.name: joint for joint in ROBOT.joints}
        self.assertAlmostEqual(joints["shoulder_lift"].to_angle(0.0), 1.75)
        self.assertLess(
            joints["shoulder_pan"].to_angle(10.0), 0.0
        )  # turns the other way
        self.assertAlmostEqual(joints["gripper"].to_angle(100.0), so100.JAW_OPEN)
        self.assertEqual(joints["gripper"].to_angle(0.0), 0.0)

    def test_registry(self) -> None:
        from robot import robots

        self.assertIs(robots.load("so100"), ROBOT)
        self.assertIsNotNone(ROBOT.live)
        self.assertIs(ROBOT.prepare, so100.resolve_ports)
        with self.assertRaises(ValueError):
            robots.load("toaster")


class ModelTest(unittest.TestCase):
    def setUp(self) -> None:
        try:
            so100.fetch()
        except OSError as error:
            self.skipTest(f"no SO-100 model: {error}")

    def test_joints_in_lerobot_order_at_lerobot_zero(self) -> None:
        model = so100.model(payload=0.5)
        joints = [label.split("/")[-1] for label in model.joint_label]
        self.assertEqual(joints[-6:], [joint.name for joint in ROBOT.joints])
        bodies = [label.split("/")[-1] for label in model.body_label]
        mass = model.body_mass.numpy()[bodies.index(so100.HAND)]
        self.assertAlmostEqual(mass, 0.093 + 0.5, places=2)
        q = model.joint_q.numpy()
        self.assertAlmostEqual(q[1], 1.75, places=5)  # shoulder_lift at lerobot 0
        self.assertAlmostEqual(q[5], so100.JAW_OPEN / 2, places=5)  # 50 % open

    def test_live_overlays_follow_the_reported_jaw_and_pan_axis(self) -> None:
        from robot.viewer import Pose

        viewer = mock.Mock()
        pose = Pose(ROBOT, viewer)
        pose.overlays.configure(Settings(60, 95, None, reach_line=True, tip_trail=True))
        with (
            mock.patch("robot.overlays.due", return_value=True),
            mock.patch("robot.overlays.rr.log") as log,
        ):
            pose.show({"t": 1.0, "joints": {"gripper": {"position": 0}}})
            pose.show({"t": 1.5, "joints": {"gripper": {"position": 50}}})
            drawn = {c.args[0]: c.args[1] for c in log.call_args_list}
            line = drawn["/model/overlays/reach"].strips.as_arrow_array().to_pylist()[0]
            np.testing.assert_allclose(line[0], [0, -0.0452, 0])
            trail = drawn["/model/overlays/trail"].strips.as_arrow_array().to_pylist()
            a, b = np.array(trail[0])
            # Only the jaw moved, by half its travel, about the hinge.
            distance = 2 * np.hypot(0.010, 0.082) * np.sin(so100.JAW_OPEN / 4)
            self.assertAlmostEqual(np.linalg.norm(b - a), distance, places=5)
            values = dict(c.args for c in viewer.log_scalar.call_args_list)
            self.assertAlmostEqual(values["tip/speed"], distance / 0.5, places=5)
            self.assertEqual(values["tip/speed"], values["tip/fastest"])
            pose.overlays.configure(Settings(60, 95, None))
            log.reset_mock()
            pose.show({"t": 2.0, "joints": {}})
            self.assertEqual(log.call_count, 3)
            self.assertTrue(
                all(isinstance(c.args[1], rr.Clear) for c in log.call_args_list)
            )

    def test_sim_holds_lerobot_zero_against_gravity(self) -> None:
        from robot.sim import SimBus

        bus = SimBus(ROBOT, targets=lambda t: ZERO)
        for _ in range(1000):
            bus.step()
        positions = bus.positions()
        for key, value in ZERO.items():
            self.assertAlmostEqual(positions[key], value, delta=4.0, msg=key)
        load = bus.sync_read("Present_Load")
        self.assertEqual(set(load), set(bus.motors))
        self.assertEqual(bus.sync_read("Torque_Limit")["gripper"], 500)


def device(calibrated: bool, calibration: dict[str, Any] | None) -> mock.Mock:
    arm = mock.Mock(is_calibrated=calibrated, calibration=calibration, id="follower")
    arm.bus = mock.Mock()
    return arm


class ConnectTest(unittest.TestCase):
    def test_matching_motors_are_left_alone(self) -> None:
        arm = device(True, {"gripper": 1})
        connect(cast(Any, arm))
        arm.connect.assert_called_once_with(calibrate=False)
        arm.bus.write_calibration.assert_not_called()

    def test_mismatch_writes_the_file_without_prompting(self) -> None:
        arm = device(False, {"gripper": 1})
        with mock.patch("builtins.print"), mock.patch("builtins.input") as prompt:
            connect(cast(Any, arm))
        prompt.assert_not_called()
        arm.connect.assert_called_once_with(calibrate=False)
        arm.bus.write_calibration.assert_called_once_with({"gripper": 1})
        arm.configure.assert_called_once()

    def test_no_calibration_file_exits(self) -> None:
        arm = device(False, {})
        with self.assertRaises(SystemExit):
            connect(cast(Any, arm))
        arm.disconnect.assert_called_once()


if __name__ == "__main__":
    unittest.main()
