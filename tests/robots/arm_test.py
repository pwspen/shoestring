# pyright: reportOptionalMemberAccess=false
import json
import math
import unittest
from dataclasses import replace
from unittest.mock import Mock, patch

import numpy as np

from robot.arm.model import loop_q
from robot.robots import arm
from robot.robots.arm import ArmSim

ROBOT, ARM = arm.ROBOT, arm.ARM
CENTRE = {f"{j.name}.pos": j.centre for j in ROBOT.joints}


def run(bus: ArmSim, seconds: float) -> dict[str, float]:
    for _ in range(int(seconds / bus.dt)):
        bus.step()
    return bus.positions()


class JointsTest(unittest.TestCase):
    def test_fold_cap_and_independent_hand_limits(self):
        goal = CENTRE | {
            "shoulder_lift.pos": 105,
            "elbow_flex.pos": 165,
            "forearm_roll.pos": 76,
            "wrist_deviation.pos": -60,
            "wrist_flex.pos": 82,
            "thumb.pos": 37,
        }
        limited = arm.limit_targets(goal)
        self.assertEqual(arm.limit_targets(limited), limited)
        self.assertEqual(limited["elbow_flex.pos"], 139)
        p, d = limited["wrist_flex.pos"], limited["wrist_deviation.pos"]
        w = ARM.wide_wrist
        self.assertAlmostEqual(
            (abs(p) / w.pitch) ** w.exponent + (abs(d) / w.side) ** w.exponent, 1
        )
        self.assertLess(d, 0)
        self.assertGreater(p, 0)
        self.assertEqual(limited["thumb.pos"], 37)

    def test_actuators_are_in_joint_space(self) -> None:
        joints = {joint.name: joint for joint in ROBOT.joints}
        lift = ARM.joints[ARM.index["shoulder_lift"]]
        motor = ARM.motors[lift.motor]
        self.assertAlmostEqual(
            joints["shoulder_lift"].actuator.peak, motor.peak * lift.ratio
        )
        self.assertIsNone(joints["shoulder_lift"].actuator.stiffness)  # a torque motor
        roll = joints["forearm_roll"].actuator
        self.assertAlmostEqual(roll.continuous, 1.7658)
        self.assertAlmostEqual(roll.speed, math.pi * 0.75, places=5)
        self.assertAlmostEqual(
            roll.peak, roll.stiffness * math.radians(ARM.arm.roll_stop)
        )
        pitch = joints["wrist_flex"]
        self.assertEqual(pitch.range, (-80, 80))
        self.assertEqual(joints["wrist_deviation"].range, (-30, 30))
        self.assertIsNotNone(pitch.actuator.stiffness)  # behind a series spring
        self.assertAlmostEqual(pitch.to_units(math.radians(30)), 30.0)
        self.assertEqual(ROBOT.grip_joints, ("thumb", "pair"))
        for name in ("thumb", "pair"):
            self.assertEqual(joints[name].range, ARM.tripod.finger_range)
        self.assertIs(ROBOT.sim, ArmSim)
        self.assertIsNone(ROBOT.live)


class ArmSimTest(unittest.TestCase):
    def test_live_loads_do_not_solve_or_draw_cables(self):
        bus = ArmSim(ROBOT, solver="lox")
        bus.viewer = Mock()
        bus.send(CENTRE | {"pair.pos": 0, "wrist_flex.pos": 20})
        with (
            patch.object(bus, "_joint_state", wraps=bus._joint_state) as state,
            patch.object(arm.bowden, "loop", side_effect=AssertionError),
            patch.object(arm.tripod, "route", side_effect=AssertionError),
            patch("rerun.log"),
        ):
            bus.step()
            state.assert_called_once_with()
            bus._render()
        values = dict(call.args for call in bus.viewer.log_scalar.call_args_list)
        for joint in ("pair", "wrist_flex"):
            torque = values["torque/" + joint]
            actuator = ROBOT.joints[ROBOT.index[joint]].actuator
            self.assertNotEqual(torque, 0)
            self.assertAlmostEqual(
                torque,
                math.radians(values["deflection/" + joint]) * actuator.stiffness,
            )
            self.assertEqual(
                bus.sync_read("Present_Load")[joint], int(1000 * torque / actuator.peak)
            )
            self.assertIn("encoder_deg/" + joint, values)
            self.assertNotIn("takeup_mm/" + joint, values)

    def test_wide_wrist_commands_match_newton(self):
        bus = ArmSim(ROBOT, solver="kinematic")
        for name, limit in (("wrist_flex", 80), ("wrist_deviation", 30)):
            j = bus.dof[name]
            for sign, bound in [
                (-1, bus.model.joint_limit_lower),
                (1, bus.model.joint_limit_upper),
            ]:
                target = sign * limit
                self.assertAlmostEqual(math.degrees(bound.numpy()[j]), target, places=4)
                bus.send(CENTRE | {name + ".pos": target})
                bus.pose()
                signals = bus.scalars() | bus.tendon_estimates()
                self.assertAlmostEqual(signals["encoder_deg/" + name], target, places=4)
                for line in arm.tripod.CHANNELS[::2]:
                    self.assertLess(
                        abs(signals["drum_mm/" + line]), 1000 * ARM.bank.pull / 2
                    )

    def test_independent_travel_under_asymmetric_load(self):
        for solver in ("featherstone", "lox", "kamino", "kinematic"):
            with self.subTest(solver=solver):
                bus = ArmSim(ROBOT, solver=solver, payload=0.1)
                targets = {
                    "thumb.pos": 30,
                    "pair.pos": 0,
                    "splay.pos": 14,
                    "wrist_deviation.pos": 10,
                }
                bus.send(CENTRE | targets)
                actual = run(bus, 0.25)
                for key, goal in targets.items():
                    if key == "thumb.pos" and solver != "kinematic":
                        # The suspended weight closes the compliant thumb. Its
                        # angle is set by both joints and the shared line.
                        self.assertLess(actual[key], goal - 3)
                        self.assertGreater(actual[key], 10)
                        self.assertGreater(bus.scalars()["line_N/thumb"], 0)
                    else:
                        self.assertAlmostEqual(actual[key], goal, delta=1.5, msg=key)
                lines = bus.tendon_estimates()
                self.assertGreater(lines["takeup_mm/pair"], lines["takeup_mm/thumb"])

    def test_guides_move_independently_and_stop(self):
        bus = ArmSim(ROBOT, solver="kinematic", balance_mm=(300, 150))
        bus.step(0.5)
        self.assertAlmostEqual(
            bus.scalars()["height_mm/lift"], ARM.arm.post * 1000 + 20
        )
        self.assertAlmostEqual(bus.scalars()["height_mm/crank"], 150)
        bus.step(4.0)
        self.assertAlmostEqual(bus.scalars()["height_mm/lift"], 160)
        bus.set_balance(0, 0)
        bus.step(4.0)
        self.assertAlmostEqual(bus.scalars()["height_mm/lift"], 130)
        self.assertAlmostEqual(bus.scalars()["height_mm/crank"], 130)

    def test_spring_forces_enter_each_drivetrain(self):
        for solver in ("featherstone", "lox"):
            bus = ArmSim(ROBOT, solver=solver)
            bus.set_balance(199, 148)
            bus.lift_slide.advance(3, 0)
            bus.crank_slide.advance(2, 0)
            tau = bus._joint_forces(np.zeros(len(ROBOT.joints)))
            load = bus.scalars()
            lift = load["balance_Nm/lift"]
            crank = load["balance_Nm/crank"]
            self.assertAlmostEqual(load["residual_Nm/lift"], 2.261, delta=0.02)
            self.assertGreater(load["mast_Nm/lift"], 0)
            if bus.closed:
                self.assertAlmostEqual(tau[1], lift, places=5)
                self.assertAlmostEqual(tau[2], 0)
                self.assertAlmostEqual(
                    tau[bus.dof["elbow_flex_crank"]], crank, places=5
                )
            else:
                self.assertAlmostEqual(tau[1], lift + crank, places=5)
                self.assertAlmostEqual(tau[2], -crank, places=5)

    def test_holds_centre_at_both_trim_limits(self):
        bus = ArmSim(ROBOT, targets=lambda t: CENTRE, solver="featherstone")
        positions = run(bus, 1.5)
        self.assertEqual(bus.crank_slide.height, bus.crank_slide.limits[0])
        self.assertEqual(bus.lift_slide.height, bus.lift_slide.limits[1])
        readings = bus.scalars()
        lift, crank = readings["residual_Nm/lift"], readings["residual_Nm/crank"]
        self.assertAlmostEqual(lift, 2.261, delta=0.02)
        self.assertAlmostEqual(crank, -1.042, delta=0.02)
        np.testing.assert_allclose(bus.torque[1:3], [lift, -crank], atol=0.01)
        for key, goal in CENTRE.items():
            self.assertAlmostEqual(
                positions[key],
                goal,
                delta=1.0
                if key.split(".")[0] in arm.grasp.PORTS
                else 0.5
                if "wrist" in key
                else 0.02,
                msg=key,
            )

    def test_payload_loads_the_lift_motor(self) -> None:
        bus = ArmSim(
            ROBOT, payload=1.0, targets=lambda t: CENTRE, solver="featherstone"
        )
        positions = run(bus, 1.5)
        readings = bus.scalars()
        for joint in ("shoulder_lift.pos", "elbow_flex.pos"):
            # The tip weight still oscillates on the finger springs while trimming.
            self.assertAlmostEqual(positions[joint], CENTRE[joint], delta=0.12)
        self.assertAlmostEqual(bus.torque[1], 6.259, delta=0.02)
        self.assertLess(bus.torque[1], bus.continuous[1])
        self.assertAlmostEqual(bus.torque[1], readings["residual_Nm/lift"], delta=0.02)
        # Lift reaches its shorter stock-spring limit before crank stops.
        self.assertEqual(readings["height_mm/lift"], 160)
        self.assertEqual(readings["stepper_rpm/lift"], 0)
        self.assertGreater(readings["height_mm/crank"], 175)
        self.assertAlmostEqual(readings["stepper_rpm/crank"], 300)
        for name in ("lift", "crank"):
            self.assertGreater(readings[f"stepper_Nm/{name}"], 0)
            self.assertEqual(readings[f"stepper_limited/{name}"], 0)
        load = bus.sync_read("Present_Load")
        self.assertEqual(set(load), set(bus.motors))
        self.assertGreater(load["shoulder_lift"], 100)  # > 10 % of peak
        self.assertEqual(bus.sync_read("Torque_Limit")["shoulder_lift"], 340)

    def test_manual_balance_overrides_sustained_motor_torque(self):
        bus = ArmSim(ROBOT, solver="featherstone", balance_mm=(136, 134))
        motors = np.zeros(len(ROBOT.joints))
        motors[1:3] = 4, -4
        for _ in range(30):
            bus._joint_forces(motors, 0.01)
        self.assertAlmostEqual(bus.lift_slide.height, 0.136)
        self.assertAlmostEqual(bus.crank_slide.height, 0.134)

    def test_torque_motors_follow_output_curve(self) -> None:
        bus = ArmSim(ROBOT, targets=lambda t: CENTRE, solver="featherstone")
        elbow = ARM.index["elbow_flex"]
        rpm = math.tau / 60
        np.testing.assert_allclose(bus.motion.speed, [204 * rpm] * 3)
        # Isolate the motor envelope. At high speed the damped controller
        # would already be braking, even with a large position error.
        request = np.full(3, 30.0)
        self.enterContext(patch.object(bus, "_torque_request", return_value=request))
        qd = bus.state.joint_qd.numpy()
        for speed, expected in (
            (0, 22),
            (90, 20),
            (95.5, 19.5),
            (152, 10),
            (204, 0),
            (320, 0),
        ):
            # Lifting with the fold holds the elbow motor still.
            qd[:3] = speed * rpm
            bus.state.joint_qd.assign(qd)
            np.testing.assert_allclose(
                bus._motors(bus.dt)[:3], [expected, expected, 22], atol=1e-5
            )
            self.assertEqual(bus._motor_speeds(qd)[elbow], 0.0)
        # Negative drive sees the same curve. Braking keeps peak in either direction.
        qd[:3] = np.array([-152, 204, 52]) * rpm
        bus.state.joint_qd.assign(qd)
        request[:] = -30
        np.testing.assert_allclose(bus._motors(bus.dt)[:3], [-10, -22, -10], atol=1e-5)
        request[:] = 30
        np.testing.assert_allclose(bus._motors(bus.dt)[:3], [22, 0, 22], atol=1e-5)

    def test_series_joints_follow_through_the_spring(self) -> None:
        bus = ArmSim(ROBOT, targets=lambda t: CENTRE, solver="featherstone")
        goal = dict(CENTRE, **{"wrist_flex.pos": 10.0, "wrist_deviation.pos": 12.0})
        bus.send(goal)
        positions = run(bus, 1.5)
        self.assertAlmostEqual(positions["wrist_flex.pos"], 10.0, delta=1.0)
        self.assertAlmostEqual(positions["wrist_deviation.pos"], 12.0, delta=1.0)
        pitch = ARM.index["wrist_flex"]
        self.assertGreater(math.degrees(bus.deflection[pitch]), 0.0)  # holding up

    def test_kamino_backends_close_the_rod_loop(self) -> None:
        # LOX, the arm's default, steps 2 ms in real time; PADMM is exact.
        for solver, dt in (("lox", 2e-3), ("kamino", 1e-3)):
            with self.subTest(solver=solver):
                bus = ArmSim(ROBOT, targets=lambda t: CENTRE, solver=solver)
                self.assertEqual((bus.closed, bus.dt), (True, dt))
                # Crank, then a pin and a lug hinge per rod.
                self.assertEqual(len(bus.dof), len(ROBOT.joints) + 5 + 9)
                for _ in range(150):
                    bus.step()
                self.assertAlmostEqual(bus.time, 150 * dt)
                q = bus.state.joint_q.numpy()
                lift, elbow = bus.dof["shoulder_lift"], bus.dof["elbow_flex"]
                # The crank stays parallel to the forearm: the loop holds.
                self.assertAlmostEqual(
                    q[bus.dof["elbow_flex_crank"]], q[lift] - q[elbow], places=2
                )
                self.assertAlmostEqual(
                    math.degrees(q[elbow]), CENTRE["elbow_flex.pos"], delta=0.05
                )
                self.assertAlmostEqual(
                    math.degrees(q[lift]),
                    CENTRE["shoulder_lift.pos"],
                    delta=0.05,
                )
                self.assertEqual(len(bus.rod_forces), 4)
                self.assertGreater(bus.rod_forces[0], 0)
                self.assertLess(bus.rod_forces[2], 0)
                self.assertAlmostEqual(
                    bus.scalars()["rod/torque"], bus._crank_torque, delta=0.15
                )

    def test_default_solver_is_kaminos_lox_backend(self) -> None:
        self.assertEqual(ROBOT.solver, "lox")
        bus = ArmSim(ROBOT, targets=lambda t: CENTRE)
        self.assertEqual(bus.dt, 2e-3)
        self.assertEqual(type(bus.solver).__name__, "SolverKamino")

    def test_rod_split_follows_the_levers(self) -> None:
        # Equal rods share a torque in proportion to their lever arms and
        # carry it exactly, whatever the solver made of the redundancy.
        bus = ArmSim(ROBOT, targets=lambda t: CENTRE, solver="featherstone")
        levers = bus.levers()
        loads = bus.split(1.5)
        self.assertAlmostEqual(sum(f * a for f, a in zip(loads, levers)), 1.5)
        for f, a in zip(loads, levers):
            self.assertAlmostEqual(f * levers[0], loads[0] * a)
        self.assertEqual(bus.rod_forces, bus.split(bus.rod_torque()))
        self.assertEqual(bus.rod_torque(), bus._crank_torque)  # the tree's

    def test_rods_transfer_torque_at_each_dead_centre(self):
        # Both crossings are back inside the mechanical limits.
        for angle, inactive in ((90 - ARM.drive.phase, 2), (180 - ARM.drive.phase, 0)):

            def posed(payload, closed, device, extra=None, degrees=angle):
                fold = math.radians(degrees)
                model = arm.model(payload, closed, device, extra)
                q = model.joint_q.numpy()
                q[1] = math.radians(90)  # both crossings clear the turret here
                q[2] = fold
                angles = dict(zip(model.joint_label, q, strict=True))
                for name, value in loop_q(ARM, angles).items():
                    q[model.joint_label.index(name)] = value
                model.joint_q.assign(q)
                return model

            bus = ArmSim(replace(ROBOT, model=posed))
            # Gravity compensation holds the crossing without a goal offset.
            bus.auto_balance = False
            for _ in range(100):
                bus.step()
            q = bus.state.joint_q.numpy()
            self.assertAlmostEqual(math.degrees(q[2]), angle, delta=0.1)
            angles = {name: q[i] for name, i in bus.dof.items()}
            for name, value in loop_q(ARM, angles).items():
                self.assertAlmostEqual(angles[name], value, delta=0.001, msg=name)
            loads = bus.rod_forces
            arms = bus.levers()
            self.assertAlmostEqual(arms[inactive], 0, delta=0.0002)
            active = 2 - inactive
            # The pair at dead centre carries nothing, the other pair shares all.
            self.assertAlmostEqual(loads[inactive], 0, delta=0.1)
            self.assertAlmostEqual(loads[active], loads[active + 1], places=6)
            torque = (loads[active] + loads[active + 1]) * arms[active]
            # Gusseted servo guides and split-pad tool at 72° and 162° fold.
            expected = 0.124 if inactive == 2 else 1.730
            self.assertAlmostEqual(abs(torque), expected, delta=0.03)
            self.assertAlmostEqual(torque, bus._crank_torque, delta=0.2)

    def test_crank_stop_limits_fold_only_when_needed(self) -> None:
        bus = ArmSim(ROBOT, solver="kinematic")
        crank = bus.dof["elbow_flex_crank"]
        minimum = ARM.drive.crank_min
        self.assertAlmostEqual(
            math.degrees(bus.model.joint_limit_lower.numpy()[crank]), minimum, places=4
        )
        for lift, fold, permitted in (
            (0, 160, 95),  # B pin would hit the lower leg
            (60, 130, 130),
            (90, 173, 139),
            (85, 182, 139),  # three-finger hand fold cap
            (-26, 175, 69),
        ):
            goal = CENTRE | {"shoulder_lift.pos": lift, "elbow_flex.pos": fold}
            sent = bus.send(goal)
            self.assertEqual(goal["elbow_flex.pos"], fold)
            self.assertEqual(sent["elbow_flex.pos"], permitted)
            bus.pose()
            q = bus.state.joint_q.numpy()
            self.assertAlmostEqual(math.degrees(q[1]), lift, places=4)
            self.assertAlmostEqual(math.degrees(q[2]), permitted, places=4)
            self.assertAlmostEqual(math.degrees(q[crank]), lift - permitted, places=4)

    def test_tree_crank_stop_opposes_overtravel(self) -> None:
        bus = ArmSim(ROBOT, solver="featherstone")
        q = bus.state.joint_q.numpy()
        q[1] = 0
        q[2] = math.radians(1 - ARM.drive.crank_min)
        bus.state.joint_q.assign(q)
        forces = bus._joint_forces(np.zeros(len(ROBOT.joints)))
        # Both joints feel the reaction, in opposite directions.
        self.assertGreater(forces[1], bus.lift_slide.pull(0).torque)
        self.assertLess(forces[2], 0)
        self.assertAlmostEqual(
            forces[1] + forces[2], bus.lift_slide.pull(0).torque, places=4
        )

    def test_kinematic_poses_the_goal_with_every_loop_closed(self) -> None:
        bus = ArmSim(ROBOT, targets=lambda t: CENTRE, solver="kinematic")
        self.assertEqual((bus.closed, bus.solver, bus.device), (True, None, "cpu"))
        goal = {
            f"{j.name}.pos": j.centre + 0.25 * (j.range[1] - j.range[0])
            for j in ROBOT.joints
        }
        bus.send(goal)
        positions, _ = bus.read()
        for key, value in goal.items():
            self.assertAlmostEqual(positions[key], value, places=3, msg=key)
        # Every hinge's two anchors meet, the four rod loops' closers included.
        m, body_q = bus.model, bus.state.body_q.numpy()

        def anchor(body: int, at: np.ndarray) -> np.ndarray:
            if body < 0:
                return at[:3]
            # Warp's quaternions are (x, y, z, w).
            p, u, w = body_q[body][:3], body_q[body][3:6], body_q[body][6]
            t = 2 * np.cross(u, at[:3])
            return p + at[:3] + w * t + np.cross(u, t)

        parents, children = m.joint_parent.numpy(), m.joint_child.numpy()
        for k, label in enumerate(m.joint_label):
            gap = anchor(parents[k], m.joint_X_p.numpy()[k]) - anchor(
                children[k], m.joint_X_c.numpy()[k]
            )
            self.assertLess(np.linalg.norm(gap), 1e-5, msg=label)
        self.assertNotIn("rod/torque", bus.scalars())  # geometric spring loads only

    def test_read_catches_up_with_the_clock(self) -> None:
        bus = ArmSim(ROBOT, targets=lambda t: CENTRE, solver="featherstone")
        positions, target = bus.read()
        self.assertEqual(target, CENTRE)
        self.assertEqual(set(positions), set(CENTRE))
        self.assertAlmostEqual(positions["thumb.pos"], 25.0, delta=0.1)
        # The supervisor sends snapshots as JSON: no numpy scalars allowed.
        json.dumps([positions, bus.sync_read("Present_Load")])


if __name__ == "__main__":
    unittest.main()
