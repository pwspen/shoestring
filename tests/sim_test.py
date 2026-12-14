import unittest
from unittest import mock

from robot.robots import arm
from robot.sim import SimBus, sweep


class SweepTest(unittest.TestCase):
    def test_stays_inside_each_range(self) -> None:
        targets = sweep(arm.ROBOT)
        for t in range(0, 200, 7):
            out = targets(float(t))
            for joint in arm.ROBOT.joints:
                low, high = joint.range
                self.assertGreaterEqual(out[f"{joint.name}.pos"], low)
                self.assertLessEqual(out[f"{joint.name}.pos"], high)


class SimBusTest(unittest.TestCase):
    def test_viewer_gets_the_model_and_every_frame(self) -> None:
        viewer = mock.Mock()
        bus = SimBus(arm.ROBOT, viewer=viewer)
        viewer.set_model.assert_called_once_with(bus.model)
        bus.read()
        viewer.log_state.assert_called_once_with(bus.state)
        logged = {call.args[0] for call in viewer.log_scalar.call_args_list}
        self.assertIn("torque/shoulder_lift", logged)
        self.assertIn("deflection/wrist_flex", logged)
        self.assertIn("sim/step_ms", logged)
        self.assertNotIn("rod/force", logged)  # the plain SimBus knows no rod

    def test_kinematic_draws_the_pose_without_dynamics(self) -> None:
        viewer = mock.Mock()
        bus = SimBus(arm.ROBOT, viewer=viewer, solver="kinematic")
        bus.read()
        viewer.log_state.assert_called_once_with(bus.state)
        logged = {call.args[0] for call in viewer.log_scalar.call_args_list}
        self.assertEqual(logged, {"sim/step_ms"})

    def test_refuses_a_model_with_other_joints(self) -> None:
        other = mock.Mock(wraps=arm.ROBOT)
        other.joints = arm.ROBOT.joints[::-1]
        other.model = arm.ROBOT.model
        other.name = "backwards"
        with self.assertRaises(ValueError):
            SimBus(other)


if __name__ == "__main__":
    unittest.main()
