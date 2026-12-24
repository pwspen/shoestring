# pyright: reportOptionalMemberAccess=false
import unittest

import newton
import numpy as np
from scipy.spatial.transform import Rotation

from robot.arm.model import loop_q
from robot.robots.arm import ARM, ROBOT, ArmSim, model
from robot.robots.damping import (
    JOINT_TO_MOTOR,
    STALE,
    CommandMotion,
    Inertia,
    damping_matrix,
)
from robot.sim import KP
from tests.robots.physics import cpu_featherstone


class InertiaTest(unittest.TestCase):
    def test_energy_matches_newton_link_velocities(self):
        # Compare the reduced matrix to independently evaluated FK, including
        # a moving crank, rods, rotated wrist, payload and reflected rotors.
        for closed in (False, True):
            with self.subTest(closed=closed):
                m = model(payload=0.35, closed=closed)
                state = m.state()
                inertia = Inertia(ARM, m, closed=closed)
                names = [label.split("/")[-1] for label in m.joint_label]

                def set_chain(array, values, names=names):
                    chain = dict.fromkeys(names, 0.0)
                    chain.update(zip(ROBOT.index, values))
                    chain.update(loop_q(ARM, chain))
                    array.assign(
                        np.array([chain[name] for name in names], dtype=np.float32)
                    )

                for fold in (0.4, 1.9):
                    set_chain(m.joint_q, [0.3, 0.5, fold, -0.5, 0.4])
                    set_chain(m.joint_qd, [0.7, -0.5, 0.8])
                    newton.eval_fk(m, m.joint_q, m.joint_qd, state)
                    poses = state.body_q.numpy()
                    twist = state.body_qd.numpy()
                    rotation = Rotation.from_quat(poses[:, 3:])
                    omega = rotation.inv().apply(twist[:, 3:])
                    linear = m.body_mass.numpy() @ (twist[:, :3] ** 2).sum(axis=1)
                    angular = np.einsum(
                        "bi,bij,bj", omega, m.body_inertia.numpy(), omega
                    )
                    rates = m.joint_qd.numpy()
                    rotor = m.joint_armature.numpy() @ (rates**2)
                    speed = JOINT_TO_MOTOR @ rates[:3]
                    mass, hold = inertia.dynamics(poses)
                    # Independent virtual work check with the thumb payload.
                    gravity_power = m.body_mass.numpy() @ (
                        twist[:, :3] @ m.gravity.numpy()[0]
                    )
                    self.assertAlmostEqual(speed @ hold, -gravity_power, places=5)
                    self.assertAlmostEqual(
                        speed @ mass @ speed, linear + angular + rotor, places=5
                    )
                    # Critical damping in every mode, including coupled motion.
                    damping = damping_matrix(mass, KP)
                    np.testing.assert_allclose(
                        damping @ damping, 4 * KP * mass, atol=1e-9
                    )
                    self.assertGreater(np.linalg.eigvalsh(damping).min(), 0)


class MotionTest(unittest.TestCase):
    def test_steps_glitches_and_gaps(self):
        motion = CommandMotion(np.full(3, 20.0))
        for i, value in enumerate([0, 0, 0.1, 0.1, 0.1, 0.2, 0.1, 0.1, 2, 4]):
            motion.sample(i * 0.02, np.full(3, value))
            np.testing.assert_array_equal(motion.velocity, 0)
            np.testing.assert_array_equal(motion.acceleration, 0)
        for i in range(40):
            motion.sample(1 + i * 0.01, np.full(3, i * 0.01))
        np.testing.assert_allclose(motion.velocity, 1, atol=0.001)
        for t in (2.0, 2.0, 2.02):
            motion.sample(t, np.zeros(3))
            np.testing.assert_array_equal(motion.velocity, 0)
            np.testing.assert_array_equal(motion.acceleration, 0)

    def test_feedforward_uses_limited_goals_and_expires(self):
        bus = ArmSim(ROBOT, solver="featherstone")
        command = {f"{j.name}.pos": j.centre for j in ROBOT.joints}
        # At the stop, the permitted fold follows lift and the elbow drive moves at half speed.
        for i in range(6):
            bus.time = 0.02 * i
            bus.send(command | {"shoulder_lift.pos": i, "elbow_flex.pos": 160})
        self.assertGreater(bus.motion.velocity[1], 0)
        self.assertAlmostEqual(bus.motion.velocity[2], bus.motion.velocity[1] / 2)
        self.assertGreater(bus.motion.acceleration[1], 0)
        speed = bus.motion.velocity.copy()
        # Only motion feedforward expires. Measured spring and gravity loads remain.
        bus.goal[:] = bus.state.joint_q.numpy()[: len(bus.goal)]
        readings = bus.scalars()
        residual = [0, readings["residual_Nm/lift"], -readings["residual_Nm/crank"]]
        request = bus._torque_request(bus.state.joint_q.numpy(), speed)
        mass = bus.inertia.matrix(bus.state.body_q.numpy())
        np.testing.assert_allclose(
            request, residual + mass @ bus.motion.acceleration, atol=1e-5
        )
        bus.time += STALE + bus.dt
        np.testing.assert_allclose(
            bus._torque_request(bus.state.joint_q.numpy(), np.zeros(3)),
            residual,
            atol=1e-5,
        )

        # A new guide target has no effect until the pulley actually moves.
        q = bus.state.joint_q.numpy()
        bus.set_balance(160, 190)
        np.testing.assert_allclose(
            bus._torque_request(q, np.zeros(3)), residual, atol=1e-5
        )
        for slide, angle in zip(
            (bus.lift_slide, bus.crank_slide), bus._angles(q), strict=True
        ):
            slide.advance(0.25, angle)
            self.assertEqual(slide.height < slide.target, not bus.arm.split.enabled)
        moved = bus.scalars()
        expected = [0, moved["residual_Nm/lift"], -moved["residual_Nm/crank"]]
        self.assertEqual(np.allclose(residual, expected), bus.arm.split.enabled)
        np.testing.assert_allclose(
            bus._torque_request(q, np.zeros(3)), expected, atol=1e-5
        )

    def test_lift_settles_with_little_overshoot(self):
        bus = cpu_featherstone()
        goal = {f"{j.name}.pos": j.centre for j in ROBOT.joints}
        goal["shoulder_lift.pos"] += 10
        bus.send(goal)
        errors = []
        # The guide still exhausts lift trim. The motor supplies the rest.
        for i in range(round(1.5 / bus.dt)):
            bus.step()
            if i % 10 == 0:
                error = bus.positions()["shoulder_lift.pos"] - goal["shoulder_lift.pos"]
                errors.append(error)
        self.assertEqual(bus.lift_slide.height, bus.lift_slide.limits[1])
        self.assertLess(max(errors), 0.25)
        self.assertLess(max(abs(e) for e in errors[-20:]), 0.05)
