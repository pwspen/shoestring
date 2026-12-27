# pyright: reportOptionalMemberAccess=false
import json
import math
import unittest
from unittest.mock import Mock, patch

import numpy as np

from robot.robots import arm
from robot.robots.arm import ArmSim
from tests.robots.physics import cpu_featherstone

ROBOT, ARM = arm.ROBOT, arm.ARM
CENTRE = {f"{j.name}.pos": j.centre for j in ROBOT.joints}


def run(bus: ArmSim, seconds: float) -> dict[str, float]:
    for _ in range(int(seconds / bus.dt)):
        bus.step()
    return bus.positions()


class JointsTest(unittest.TestCase):
    def test_fold_cap_and_independent_hand_limits(self):
        # At 40° lift the forearm floor caps the fold short of the guide.
        goal = CENTRE | {
            "shoulder_lift.pos": 40,
            "elbow_flex.pos": 165,
            "forearm_roll.pos": 76,
            "wrist_deviation.pos": -60,
            "wrist_flex.pos": 82,
            "thumb.pos": 37,
        }
        limited = arm.limit_targets(goal)
        self.assertEqual(arm.limit_targets(limited), limited)
        self.assertEqual(limited["elbow_flex.pos"], 135)
        p, d = limited["wrist_flex.pos"], limited["wrist_deviation.pos"]
        w = ARM.wide_wrist
        self.assertAlmostEqual(
            (abs(p) / w.pitch) ** w.exponent + (abs(d) / w.side) ** w.exponent, 1
        )
        self.assertLess(d, 0)
        self.assertGreater(p, 0)
        self.assertEqual(limited["thumb.pos"], 37)

    def test_curl_requires_full_splay(self):
        if ARM.integrated:
            limited = arm.limit_targets(CENTRE | {"thumb.pos": -45, "pair.pos": -30})
            for name in arm.PORTS:
                self.assertAlmostEqual(
                    limited[name + ".pos"], math.degrees(ARM.ribbed.pinch)
                )
            self.assertNotIn("splay.pos", limited)
            return
        goal = CENTRE | {"thumb.pos": -45, "pair.pos": -30}
        for spread in (0, 9, 17.9, 18):
            limited = arm.limit_targets(goal | {"splay.pos": spread})
            for key in ("thumb.pos", "pair.pos"):
                self.assertEqual(limited[key], goal[key] if spread == 18 else 0)

    def test_split_fold_rechecks_curl_after_guiding_splay(self):
        split = arm.spec.load(split=True)
        goal = CENTRE | {
            "shoulder_lift.pos": split.split.lift,
            "elbow_flex.pos": sum(split.split.guide) / 2,
            "splay.pos": split.fingers.splay,
            "thumb.pos": -45,
            "pair.pos": -45,
        }
        with (
            patch.object(arm, "ARM", split),
            patch.object(arm, "ROBOT", Mock(joints=arm.joints(split))),
        ):
            limited = arm.limit_targets(goal)
        self.assertAlmostEqual(limited["splay.pos"], split.fingers.splay / 2)
        self.assertEqual(limited["thumb.pos"], 0)
        self.assertEqual(limited["pair.pos"], 0)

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
        spring_limit = roll.stiffness * math.radians(ARM.arm.roll_stop)
        if ARM.split.enabled:
            self.assertLess(ARM.split.roll_limit, spring_limit)
            self.assertEqual(roll.peak, ARM.split.roll_limit)
        else:
            self.assertAlmostEqual(roll.peak, spring_limit)
        pitch = joints["wrist_flex"]
        self.assertEqual(pitch.range, (-80, 80))
        self.assertEqual(joints["wrist_deviation"].range, (-30, 30))
        self.assertIsNotNone(pitch.actuator.stiffness)  # behind a series spring
        self.assertAlmostEqual(pitch.to_units(math.radians(30)), 30.0)
        self.assertEqual(ROBOT.grip_joints, ("thumb", "pair"))
        for name in ("thumb", "pair"):
            self.assertEqual(
                joints[name].range,
                arm.installed.limits(ARM) if ARM.integrated else ARM.fingers.curl_range,
            )
        self.assertIs(ROBOT.sim, ArmSim)
        self.assertIsNone(ROBOT.live)


class ArmSimTest(unittest.TestCase):
    @unittest.skipIf(ARM.integrated, "jointed yokes only")
    def test_fast_trigger_waits_for_both_yokes_then_uncrosses_before_release(self):
        bus = ArmSim(ROBOT, solver="kinematic")
        d = bus.drive
        pinch = d.pose(0, 0, 0)
        spread = d.pose(0, 0, d.spread)
        fist = d.pose(d.closed, d.closed, d.spread)
        bus.send(CENTRE | {"thumb.pos": -45, "pair.pos": -45, "splay.pos": 18})
        waiting = bus._drum_command(pinch)
        pinch[1] = d.spread
        np.testing.assert_allclose(bus._drum_command(pinch), waiting)
        winding = bus._drum_command(spread)
        self.assertTrue(np.all(winding[:2] > waiting[:2]))
        bus.send(CENTRE | {"thumb.pos": 0, "pair.pos": 0, "splay.pos": 0})
        self.assertAlmostEqual(bus._drum_command(fist)[2], winding[2])
        self.assertLess(bus._drum_command(spread)[2], winding[2])

    @unittest.skipUnless(ARM.split.enabled and not ARM.integrated, "split tendons only")
    def test_roll_pays_out_the_grip_and_feels_its_load(self):
        bus = ArmSim(ROBOT, solver="lox")
        q, qd = bus._joint_state()
        i = bus.roll_axis
        q[i] = math.radians(60)
        payout, lever = arm.SPANS.at(q[i])
        bus.drum = bus._drum_command(q[bus.hand_axes]) - payout[3:]
        before = bus.drum.copy()
        bus._motors(bus.dt, (q, qd))
        self.assertTrue(np.allclose(bus.drum, before))
        empty = np.zeros(len(ROBOT.joints))
        grip = empty.copy()
        grip[bus.ports] = 10 * bus.radii
        delta = bus._joint_forces(grip, state=(q, qd)) - bus._joint_forces(
            empty, state=(q, qd)
        )
        self.assertNotIn("bank_roll", bus.motors)
        self.assertAlmostEqual(delta[i], -delta[bus.bank_axis])
        q[bus.bank_axis] = q[i]
        self.assertEqual(bus.relative_roll(q), 0)
        self.assertAlmostEqual(delta[i], -10 * sum(lever[3:]), places=6)

    @unittest.skipUnless(ARM.split.enabled, "passive carrier")
    def test_free_carrier_follows_without_a_motor(self):
        bus = ArmSim(ROBOT, solver="lox")
        bus.send(CENTRE | {"forearm_roll.pos": 30})
        run(bus, 0.6)
        q, v = bus._joint_state()
        self.assertAlmostEqual(
            math.degrees(q[bus.bank_axis]), 0 if ARM.integrated else 30, delta=3
        )
        self.assertLess(abs(bus.relative_roll(q)), math.radians(3))
        self.assertEqual(bus.bank_history.maxlen, 6)
        self.assertLess(abs(v[bus.bank_axis]), 0.5)

    def test_combined_wrist_step_respects_every_drum(self):
        bus = ArmSim(ROBOT, solver="lox")
        q, qd = bus._joint_state()
        for pitch, side in ((0, 0), (60, 10), (-50, -12)):
            pose = np.radians([pitch, side])
            q[bus.wrist] = bus.horn[bus.wrist] = pose
            bus.goal[bus.wrist] = pose + np.array([0.1, -0.2])
            bus._motors(bus.dt, (q, qd))
            delta = bus.horn[bus.wrist] - pose
            self.assertAlmostEqual(delta[1], -2 * delta[0], places=6)
            jac = arm.wide_wrist.route(ARM, *pose).jac
            winding = jac @ delta / (np.array(ARM.bank.pitches[::2]) / 2)
            self.assertAlmostEqual(
                max(abs(winding)) / bus.dt, ARM.motors["sts3215"].speed, places=4
            )
            goal = CENTRE | {"wrist_flex.pos": pitch, "wrist_deviation.pos": side}
            speed = math.radians(arm.trim_rates(goal)["wrist_deviation"])
            self.assertAlmostEqual(
                max(abs(jac[:, 1])) * speed, ARM.motors["sts3215"].speed * 0.010
            )

    def test_live_loads_do_not_solve_cables(self):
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
                    **({} if ARM.integrated else {"splay.pos": 14}),
                    "wrist_deviation.pos": 10,
                }
                bus.send(CENTRE | targets)
                # The thumb now starts near pinch. Let the drum unwind and
                # the suspended load settle after the longer opening move.
                actual = run(bus, 0.5)
                for key, goal in targets.items():
                    if (
                        key == "thumb.pos"
                        and solver != "kinematic"
                        and not ARM.integrated
                    ):
                        # The suspended weight closes the compliant thumb. Its
                        # angle is set by both joints and the shared line.
                        self.assertLess(actual[key], goal - 3)
                        self.assertGreater(actual[key], 10)
                        self.assertGreater(bus.scalars()["line_N/thumb"], 0)
                    else:
                        self.assertAlmostEqual(actual[key], goal, delta=1.5, msg=key)
                lines = bus.tendon_estimates()
                self.assertFalse(any(key.startswith("slide_mm/") for key in lines))
                self.assertGreater(lines["takeup_mm/pair"], lines["takeup_mm/thumb"])

    @unittest.skipIf(ARM.split.enabled, "adjustable guide study")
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
            self.assertAlmostEqual(
                load["residual_Nm/lift"], load["ideal_Nm/lift"] - lift - 0.5 * crank
            )
            if ARM.integrated:
                self.assertGreater(lift, 0)
                self.assertEqual(crank, 0)
                self.assertAlmostEqual(
                    load["per_spring_N/lift"] * 2, load["tension_N/lift"]
                )
            elif ARM.split.enabled:
                self.assertGreater(load["return_N/lift"], 0)
                self.assertNotIn("mast_Nm/lift", load)
            else:
                self.assertGreater(load["mast_Nm/lift"], 0)
            self.assertEqual(crank != 0, ARM.split.enabled and not ARM.integrated)
            self.assertAlmostEqual(tau[1], lift + crank)
            self.assertAlmostEqual(tau[2], -crank)

    def test_holds_centre_at_installed_posts(self):
        bus = cpu_featherstone(targets=lambda t: CENTRE)
        positions = run(bus, 1.5)
        self.assertEqual(bus.crank_slide.height, ARM.balance.crank.minimum)
        self.assertEqual(bus.lift_slide.height, bus.lift_slide.limits[1])
        readings = bus.scalars()
        lift, crank = readings["residual_Nm/lift"], readings["residual_Nm/crank"]
        self.assertLess(abs(lift), bus.continuous[1])
        self.assertLess(abs(crank), bus.continuous[2])
        np.testing.assert_allclose(bus.torque[1:3], [lift, -crank], atol=0.01)
        for key, goal in CENTRE.items():
            if key == "wrist_flex.pos" and ARM.split.enabled:
                # Static sag with both UVC assemblies on the extended hand.
                self.assertAlmostEqual(
                    positions[key],
                    goal - (0.59 if ARM.integrated else 0.71),
                    delta=0.02,
                )
                continue
            self.assertAlmostEqual(
                positions[key],
                goal,
                delta=1.0
                if key.split(".")[0] in arm.grasp.PORTS
                else 0.55
                if "wrist" in key
                else 0.02,
                msg=key,
            )

    def test_payload_loads_the_lift_motor(self) -> None:
        bus = cpu_featherstone(payload=1.0, targets=lambda t: CENTRE)
        positions = run(bus, 1.5)
        readings = bus.scalars()
        for joint in ("shoulder_lift.pos", "elbow_flex.pos"):
            # The tip weight still oscillates on the finger springs while trimming.
            self.assertAlmostEqual(positions[joint], CENTRE[joint], delta=0.12)
        self.assertGreater(bus.torque[1], 0)
        if ARM.integrated:
            self.assertGreater(readings["ideal_Nm/lift"], bus.continuous[1])
            self.assertAlmostEqual(readings["balance_Nm/lift"], 4.79, delta=0.02)
        self.assertLess(bus.torque[1], bus.continuous[1])
        self.assertAlmostEqual(bus.torque[1], readings["residual_Nm/lift"], delta=0.05)
        self.assertEqual(readings["height_mm/lift"], bus.lift_slide.limits[1] * 1000)
        self.assertEqual(readings["stepper_rpm/lift"], 0)
        self.assertEqual(
            readings["balance_Nm/crank"] != 0, ARM.split.enabled and not ARM.integrated
        )
        self.assertEqual(readings["stepper_rpm/crank"], 0)
        for name in ("lift", "crank"):
            self.assertEqual(readings[f"stepper_Nm/{name}"] > 0, not ARM.split.enabled)
            self.assertEqual(readings[f"stepper_limited/{name}"], 0)
        load = bus.sync_read("Present_Load")
        self.assertEqual(set(load), set(bus.motors))
        # The passive bank with McMaster springs holds this pose at about 10% of peak.
        lift = ROBOT.joints[1].actuator
        self.assertAlmostEqual(
            load["shoulder_lift"] * lift.peak / 1000,
            readings["residual_Nm/lift"],
            delta=0.05 + lift.peak / 1000,
        )
        if ARM.split.enabled and not ARM.integrated:
            self.assertAlmostEqual(load["shoulder_lift"], 105, delta=3)
        else:
            self.assertGreater(load["shoulder_lift"], 100)
        self.assertEqual(bus.sync_read("Torque_Limit")["shoulder_lift"], 340)

    def test_manual_balance_overrides_sustained_motor_torque(self):
        bus = ArmSim(ROBOT, solver="featherstone", balance_mm=(136, 134))
        motors = np.zeros(len(ROBOT.joints))
        motors[1:3] = 4, -4
        for _ in range(30):
            bus._joint_forces(motors, 0.01)
        expected = (
            (ARM.trio.direct.post / 1000, ARM.balance.crank.minimum)
            if ARM.integrated
            else ARM.split.counterweight.posts
            if ARM.split.enabled
            else (0.136, 0.134)
        )
        self.assertFalse(bus.auto_balance)
        np.testing.assert_allclose(
            [bus.lift_slide.height, bus.crank_slide.height], expected
        )

    def test_torque_motors_follow_output_curve(self) -> None:
        bus = ArmSim(ROBOT, targets=lambda t: CENTRE, solver="featherstone")
        elbow = ARM.index["elbow_flex"]
        rpm = math.tau / 60
        ratio = 1 if ARM.integrated else 2
        np.testing.assert_allclose(
            bus.motion.speed, np.array([204, 204 / ratio, 102]) * rpm
        )
        # Isolate the motor envelope. At high speed the damped controller
        # would already be braking, even with a large position error.
        request = np.full(3, 50.0)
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
            qd[:3] = speed * rpm * np.array([1, 1 / ratio, 0.5 / ratio])
            bus.state.joint_qd.assign(qd)
            np.testing.assert_allclose(
                bus._motors(bus.dt)[:3], [expected, ratio * expected, 44], atol=1e-5
            )
            self.assertEqual(bus._motor_speeds(qd)[elbow], 0.0)
        # Negative drive sees the same curve. Braking keeps peak in either direction.
        qd[:3] = np.array([-152, 204 / ratio, 102 / ratio - 76]) * rpm
        bus.state.joint_qd.assign(qd)
        request[:] = -50
        np.testing.assert_allclose(
            bus._motors(bus.dt)[:3], [-10, -22 * ratio, -20], atol=1e-5
        )
        request[:] = 50
        np.testing.assert_allclose(bus._motors(bus.dt)[:3], [22, 0, 44], atol=1e-5)

    def test_series_joints_follow_through_the_spring(self) -> None:
        bus = cpu_featherstone(targets=lambda t: CENTRE)
        goal = dict(CENTRE, **{"wrist_flex.pos": 10.0, "wrist_deviation.pos": 12.0})
        bus.send(goal)
        positions = run(bus, 1.5)
        self.assertAlmostEqual(positions["wrist_flex.pos"], 10.0, delta=1.0)
        self.assertAlmostEqual(positions["wrist_deviation.pos"], 12.0, delta=1.0)
        pitch = ARM.index["wrist_flex"]
        self.assertGreater(math.degrees(bus.deflection[pitch]), 0.0)  # holding up

    def test_kamino_backends_load_the_capstans(self) -> None:
        # LOX, the arm's default, steps 2 ms in real time; PADMM is exact.
        for solver, dt in (("lox", 2e-3), ("kamino", 1e-3)):
            with self.subTest(solver=solver):
                bus = ArmSim(ROBOT, targets=lambda t: CENTRE, solver=solver)
                self.assertEqual((bus.closed, bus.dt), (True, dt))
                self.assertEqual(
                    len(bus.dof),
                    len(ROBOT.joints)
                    + (0 if ARM.integrated else 5)
                    + int(ARM.split.enabled),
                )
                for _ in range(150):
                    bus.step()
                self.assertAlmostEqual(bus.time, 150 * dt)
                q = bus.state.joint_q.numpy()
                lift, elbow = bus.dof["shoulder_lift"], bus.dof["elbow_flex"]
                self.assertAlmostEqual(
                    math.degrees(q[elbow]), CENTRE["elbow_flex.pos"], delta=0.05
                )
                self.assertAlmostEqual(
                    math.degrees(q[lift]),
                    CENTRE["shoulder_lift.pos"],
                    delta=0.05,
                )
                readings = bus.scalars()
                if ARM.integrated:
                    self.assertNotIn("capstan/lift/Nm", readings)
                    self.assertAlmostEqual(
                        readings["capstan/elbow/delta_N"] * 0.0575,
                        readings["capstan/elbow/Nm"],
                    )
                    continue
                for key in ("lift", "elbow"):
                    a, b = (readings[f"capstan/{key}/{s}_N"] for s in "AB")
                    self.assertAlmostEqual(a + b, 800)
                    self.assertAlmostEqual(
                        (a - b) * 0.07, readings[f"capstan/{key}/Nm"]
                    )

    def test_default_solver_is_kaminos_lox_backend(self) -> None:
        self.assertEqual(ROBOT.solver, "lox")
        bus = ArmSim(ROBOT, targets=lambda t: CENTRE)
        self.assertEqual(bus.dt, 2e-3)
        self.assertEqual(type(bus.solver).__name__, "SolverKamino")

    def test_capstan_virtual_work(self):
        bus = ArmSim(ROBOT, solver="featherstone")
        efforts = np.zeros(len(ROBOT.joints))
        efforts[1:3] = (12, 30)
        q = bus.state.joint_q.numpy()
        speeds = np.zeros_like(q)
        speeds[1:3] = [0.8, -0.4]
        forces = bus._joint_forces(efforts) - bus._joint_forces(efforts * 0)
        np.testing.assert_allclose(forces[1:3], [-3, 30])
        self.assertAlmostEqual(
            forces @ speeds, efforts[:3] @ bus._motor_speeds(speeds)[:3], places=5
        )

    def test_crank_stop_limits_fold_only_when_needed(self) -> None:
        bus = ArmSim(ROBOT, solver="kinematic")
        self.assertNotIn("elbow_flex_crank", bus.dof)
        for lift, fold, permitted in (
            (0, 160, 95),  # B pin would hit the lower leg
            (60, 130, 130),
            (90, 173, 173 if ARM.split.enabled else 139),
            (90, 182, 180 if ARM.split.enabled else 139),
            (85, 182, 180 if ARM.split.enabled else 139),  # full fold needs 85°
            (70, 182, 165 if ARM.split.enabled else 139),  # floor inside the band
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
            self.assertAlmostEqual(
                math.degrees(bus._angles(q)[1]), lift - permitted, places=4
            )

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
        # Every hinge's two anchors meet, including the hand.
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
        self.assertAlmostEqual(positions["thumb.pos"], CENTRE["thumb.pos"], delta=0.1)
        # The supervisor sends snapshots as JSON: no numpy scalars allowed.
        json.dumps([positions, bus.sync_read("Present_Load")])


if __name__ == "__main__":
    unittest.main()
