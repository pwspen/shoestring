# pyright: reportOptionalMemberAccess=false
import argparse
import json
import math
import os
import socket
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from robot.robots import arm, so100
from robot.service import describe
from robot.viewer import Pose, follow_service, open_viewer, rerun_address


class RerunAddressTest(unittest.TestCase):
    def test_live_recording_uses_both_sinks(self):
        args = argparse.Namespace(
            no_rerun=False,
            rrd=Path("full.rrd"),
            rerun="rerun+http://localhost:9876/proxy",
        )
        with (
            mock.patch("newton.viewer.ViewerRerun") as create,
            mock.patch("robot.viewer.running", return_value=None),
            mock.patch("rerun.set_sinks") as sinks,
            mock.patch("rerun.FileSink") as file,
            mock.patch("rerun.GrpcSink") as grpc,
            mock.patch("rerun.send_blueprint"),
            mock.patch.dict(os.environ),
        ):
            open_viewer(args)
        self.assertIsNone(create.call_args.kwargs["record_to_rrd"])
        file.assert_called_once_with("full.rrd")
        grpc.assert_called_once_with(args.rerun)
        sinks.assert_called_once_with(file.return_value, grpc.return_value)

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

    def test_nothing_configured_is_nowhere(self) -> None:
        self.assertIsNone(rerun_address(None, {}))


SERVICE = describe("127.0.0.1", 7802, 7803)


class FollowServiceTest(unittest.TestCase):
    def test_reconnects_and_resends_the_model_when_the_service_restarts(self) -> None:
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        path = Path(folder.name) / "rerun.json"
        path.write_text("{}")
        viewer = mock.Mock()
        frames = viewer.begin_frame
        resend = mock.Mock()
        with mock.patch("rerun.connect_grpc") as connect:
            follow_service(viewer, path, resend, every=0)
            viewer.begin_frame(1.0)
            connect.assert_not_called()  # the same service
            with socket.create_server(("127.0.0.1", 0)) as server:
                service = describe("127.0.0.1", 1, server.getsockname()[1])
                path.write_text(json.dumps(service))
                os.utime(path, ns=(1, 1))  # surely a new stamp
                viewer.begin_frame(2.0)
                deadline = time.monotonic() + 5
                while not connect.called and time.monotonic() < deadline:
                    time.sleep(0.01)
            connect.assert_called_once()
            self.assertEqual(connect.call_args.args[0], service["address"])
            time.sleep(0.05)  # let the thread finish
            viewer.begin_frame(3.0)
            resend.assert_called_once_with()
            viewer.begin_frame(4.0)
        resend.assert_called_once()
        self.assertEqual(
            [c.args[0] for c in frames.call_args_list], [1.0, 2.0, 3.0, 4.0]
        )


class PoseTest(unittest.TestCase):
    def test_live_load_uses_stall_torque_for_all_six_servos(self) -> None:
        viewer = mock.Mock()
        with mock.patch("newton.eval_fk"):
            robot = mock.Mock(
                joints=so100.ROBOT.joints, fingertips=so100.ROBOT.fingertips
            )
            robot.model.return_value.body_label = ["jaw", "gripper"]
            robot.model.return_value.state.return_value.body_q.numpy.return_value = (
                np.zeros((2, 7))
            )
            pose = Pose(robot, viewer)
            joints = {j.name: {"load": -50.0, "torque_limit": 30} for j in robot.joints}
            pose.show({"t": 1.0, "joints": joints})
        values = dict(call.args for call in viewer.log_scalar.call_args_list)
        self.assertEqual(len(joints), 6)
        for name in joints:
            self.assertEqual(values[f"load/{name}"], -50.0)
            self.assertAlmostEqual(values[f"motor_load/{name}"], 1.45)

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
        viewer.log_scalar.assert_any_call("load/shoulder_pan", 12.0)
        viewer.end_frame.assert_called_once()
        after = pose.state.body_q.numpy()
        self.assertFalse((before[1:] == after[1:]).all())  # the arm turned


if __name__ == "__main__":
    unittest.main()
