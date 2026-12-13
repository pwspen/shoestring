import unittest
from typing import Any, cast
from unittest import mock

from robot.main import connect, rerun_address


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

    def test_nothing_configured_spawns_a_window(self) -> None:
        self.assertIsNone(rerun_address(None, {}))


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
