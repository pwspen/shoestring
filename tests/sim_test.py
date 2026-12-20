import unittest
from unittest import mock

from newton.solvers import SolverKamino

from robot.control.settings import Settings
from robot.play.playground import Playground
from robot.robots import arm
from robot.sim import SimBus, sweep


class SweepTest(unittest.TestCase):
    def test_stays_inside_each_range(self) -> None:
        targets = sweep(arm.ROBOT)
        for t in range(0, 200, 7):
            out = targets(float(t))
            self.assertGreaterEqual(
                out["shoulder_lift.pos"] - out["elbow_flex.pos"],
                arm.ARM.drive.crank_min - 1e-9,
            )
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
        self.assertIn("sim/realtime", logged)
        self.assertIn("sim/dropped_s", logged)
        self.assertNotIn("rod/force", logged)  # the plain SimBus knows no rod

    def test_slow_steps_cannot_build_up_a_backlog_between_samples(self):
        bus = SimBus(arm.ROBOT, solver="lox")
        bus.configure_overlays(Settings(50, 95, None))
        # Pause for 101 ms. Three slow steps use the 15 ms budget.
        # Carry only 1 ms into the next 21.5 ms interval, enough for 11 steps.
        times = [0, 0.101, 0.107, 0.113, 0.119, 0.1225] + [0.123] * 11
        with (
            mock.patch("robot.sim.time") as clock,
            mock.patch.object(bus, "graph", None),
            mock.patch.object(bus, "step") as step,
            mock.patch.object(bus, "targets", wraps=bus.targets) as samples,
        ):
            clock.perf_counter.side_effect = times
            bus.read()
            bus.read()
            self.assertEqual(step.call_count, 3)
            self.assertAlmostEqual(bus.dropped, 0.094)
            self.assertAlmostEqual(bus.step_ms, 6)
            self.assertAlmostEqual(bus.realtime, 0.006 / 0.101)
            bus.read()
            self.assertEqual(step.call_count, 14)
            self.assertEqual(samples.call_count, 3)
            self.assertAlmostEqual(bus.dropped, 0.094)

    def test_arm_plots_only_the_three_motor_torque_magnitudes(self) -> None:
        viewer = mock.Mock()
        bus = SimBus(arm.ROBOT, viewer=viewer)
        bus.torque[:] = [-1.25, 2.5, -3.75, 1, 2, 3, 4, 5, 6]
        bus._render()
        values = dict(call.args for call in viewer.log_scalar.call_args_list)
        loads = {k: v for k, v in values.items() if k.startswith("motor_load/")}
        self.assertEqual(
            loads,
            {
                "motor_load/shoulder_pan": 1.25,
                "motor_load/shoulder_lift": 1.25,
                "motor_load/elbow_flex": 1.875,
            },
        )
        self.assertEqual(values["torque/elbow_flex"], -3.75)
        self.assertEqual(values["torque/thumb"], 4)

    def test_kinematic_draws_the_pose_without_dynamics(self) -> None:
        viewer = mock.Mock()
        bus = SimBus(arm.ROBOT, viewer=viewer, solver="kinematic")
        bus.read()
        viewer.log_state.assert_called_once_with(bus.state)
        logged = {call.args[0] for call in viewer.log_scalar.call_args_list}
        self.assertEqual(
            logged, {"sim/step_ms", "rate/control", "tip/speed", "tip/fastest"}
        )

    def test_overlays_draw_without_a_playground(self) -> None:
        from robot.robots import so100

        for robot in (arm.ROBOT, so100.ROBOT):
            with self.subTest(robot=robot.name):
                try:
                    bus = SimBus(robot, viewer=mock.Mock(), solver="kinematic")
                except OSError as error:
                    self.skipTest(str(error))
                self.assertIsNone(bus.play)
                bus.configure_overlays(
                    Settings(
                        60, 95, None, reach_line=True, tip_trail=True, fade_time=0.25
                    )
                )
                with (
                    mock.patch("robot.overlays.due", return_value=True),
                    mock.patch("robot.overlays.rr.log") as log,
                ):
                    bus.read()
                    bus.step(0.125)
                    bus.read()
                paths = {c.args[0] for c in log.call_args_list}
                self.assertTrue(
                    {
                        "/model/overlays/reach",
                        "/model/overlays/trail",
                        "/model/overlays/readout",
                    }
                    <= paths
                )
                self.assertFalse(any(p.startswith("/model/play") for p in paths))
                self.assertEqual(bus.overlays.trail.seconds, 0.25)

    def test_lox_is_kaminos_lox_backend_stepping_two_milliseconds(self) -> None:
        bus = SimBus(arm.ROBOT, solver="lox")
        self.assertEqual((bus.closed, bus.kinematic, bus.dt), (True, False, 2e-3))
        assert isinstance(bus.solver, SolverKamino)
        config = bus.solver._config  # Kamino keeps its config private
        self.assertEqual(config.dynamics_solver, "lox")
        self.assertTrue(config.sparse_jacobian)
        bus.step()
        bus.step()
        self.assertAlmostEqual(bus.time, 4e-3)
        # PADMM keeps the 1 ms step.
        self.assertEqual(SimBus(arm.ROBOT, solver="kamino").dt, 1e-3)

    def test_a_playground_collides_and_is_scored_every_read(self) -> None:
        viewer = mock.Mock()
        with mock.patch("robot.play.playground.rr.log") as log:
            bus = SimBus(arm.ROBOT, viewer=viewer, play=Playground(arm.ROBOT))
            bus.read()
        self.assertIsNotNone(bus.contacts)
        # The props' free joints have six dofs each: forces cover them all.
        joint_f = bus.control.joint_f
        assert joint_f is not None
        self.assertEqual(len(joint_f), bus.model.joint_dof_count)
        logged = {call.args[0] for call in viewer.log_scalar.call_args_list}
        self.assertLessEqual({"play/targets", "play/knocked", "play/seconds"}, logged)
        self.assertIn(
            "/model/play/target", {call.args[0] for call in log.call_args_list}
        )
        self.assertIsNone(SimBus(arm.ROBOT).contacts)  # no props, nothing to hit

    def test_refuses_a_model_with_other_joints(self) -> None:
        other = mock.Mock(wraps=arm.ROBOT)
        other.joints = arm.ROBOT.joints[::-1]
        other.model = arm.ROBOT.model
        other.name = "backwards"
        with self.assertRaises(ValueError):
            SimBus(other)


if __name__ == "__main__":
    unittest.main()
