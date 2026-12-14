# pyright: reportOptionalMemberAccess=false
import math
import unittest
from unittest import mock

from robot.robots import arm
from robot.service import describe
from robot.viewer import Pose, rerun_address


class RerunAddressTest(unittest.TestCase):
    def test_flag_wins(self) -> None:
        env = {"RERUN_ADDRESS": "rerun+http://a:1/proxy", "GRPC_PORT": "2"}
        self.assertEqual(
            rerun_address("rerun+http://b:3/proxy", env), "rerun+http://b:3/proxy"
        )

    def test_environment_then_the_service_port(self) -> None:
        env = {"RERUN_ADDRESS": "rerun+http://a:1/proxy", "GRPC_PORT": "2"}
        self.assertEqual(rerun_address(None, env), "rerun+http://a:1/proxy")
        self.assertEqual(
            rerun_address("", {"GRPC_PORT": "2"}), "rerun+http://127.0.0.1:2/proxy"
        )

    def test_then_the_running_service(self) -> None:
        self.assertEqual(rerun_address(None, {}, SERVICE), SERVICE["address"])
        self.assertEqual(
            rerun_address(None, {"GRPC_PORT": "2"}, SERVICE),
            "rerun+http://127.0.0.1:2/proxy",
        )

    def test_nothing_configured_spawns_a_window(self) -> None:
        self.assertIsNone(rerun_address(None, {}))


SERVICE = describe("127.0.0.1", 7802, 7803)


class PoseTest(unittest.TestCase):
    def test_poses_the_model_from_reported_angles(self) -> None:
        viewer = mock.Mock()
        pose = Pose(arm.ROBOT, viewer)
        viewer.set_model.assert_called_once_with(pose.model)
        before = pose.state.body_q.numpy().copy()
        pose.show(
            {
                "t": 2.5,
                "joints": {
                    "shoulder_pan": {"position": 30.0, "load": 12.0},
                    "shoulder_lift": {"position": None},
                },
            }
        )
        self.assertAlmostEqual(pose.q[0], math.radians(30))
        viewer.begin_frame.assert_called_once_with(2.5)
        viewer.log_state.assert_called_once_with(pose.state)
        viewer.log_scalar.assert_called_once_with("load/shoulder_pan", 12.0)
        viewer.end_frame.assert_called_once()
        after = pose.state.body_q.numpy()
        self.assertFalse((before[1:] == after[1:]).all())  # the arm turned


if __name__ == "__main__":
    unittest.main()
