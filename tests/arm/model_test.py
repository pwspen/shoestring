# pyright: reportOptionalMemberAccess=false, reportArgumentType=false
import unittest

import newton
import numpy as np

from robot.arm import parts, spec
from robot.arm.model import build
from robot.robots.robot import point

ARM = spec.load()
BODIES = parts.assembly(ARM, mounted=True)[0]


class ModelTest(unittest.TestCase):
    def test_layout(self):
        model = build(ARM)
        self.assertEqual(model.joint_dof_count, len(ARM.joints))
        self.assertEqual(model.body_count, len(ARM.joints))
        # Only the claw keeps separate contact spans per material.
        for i, name in enumerate(model.body_label):
            count = np.count_nonzero(model.shape_body.numpy() == i)
            if name in ("hand", "jaw"):
                self.assertGreater(count, 1)
            else:
                self.assertEqual(count, len({s.material for s in BODIES[name]}))
        for joint, mass in zip(ARM.joints, model.body_mass.numpy()):
            expected, _, _ = parts.mass_properties(BODIES[joint.link])
            self.assertAlmostEqual(mass, expected, places=3)

    def test_pads_meet_and_open_about_one_hinge(self):
        model = build(ARM)
        state = model.state()
        hand, jaw = (model.body_label.index(name) for name in ("hand", "jaw"))
        pads = {
            model.shape_body.numpy()[i]: model.shape_source[i].vertices
            for i, material in enumerate(model.shape_label)
            if material == "carbon" and model.shape_body.numpy()[i] in (hand, jaw)
        }
        self.assertAlmostEqual(pads[hand][:, 1].max(), 0)
        self.assertAlmostEqual(pads[jaw][:, 1].min(), 0)
        np.testing.assert_allclose(pads[jaw][:, 0].max(), ARM.claw_tip[0])
        q = model.joint_q.numpy()
        q[:] = 0
        for fraction in (0, 0.5, 1):
            angle = ARM.jaw_open * fraction
            q[ARM.index["gripper"]] = angle
            model.joint_q.assign(q)
            newton.eval_fk(model, model.joint_q, model.joint_qd, state)
            poses = state.body_q.numpy()
            fixed = poses[hand, :3] + [pads[hand][:, 0].max(), 0, 0]
            moving = point(poses[jaw], np.array(ARM.claw_tip))
            self.assertAlmostEqual(
                np.linalg.norm(moving - fixed),
                2 * ARM.claw_tip[0] * np.sin(angle / 2),
                places=6,
            )

    def test_payload_is_a_solid_ball_at_the_moving_tip(self):
        model = build(ARM, payload=1.0)
        shape = model.shape_label.index("caption/1.0kg")
        jaw = model.body_label.index("jaw")
        self.assertEqual(model.shape_body.numpy()[shape], jaw)
        self.assertEqual(model.shape_type.numpy()[shape], newton.GeoType.SPHERE)
        radius = model.shape_scale.numpy()[shape, 0]
        self.assertAlmostEqual(radius, 0.025)
        tip = ARM.claw_tip
        np.testing.assert_allclose(model.shape_transform.numpy()[shape, :3], tip)
        bare = build(ARM)
        mass = float(bare.body_mass.numpy()[jaw])
        com = bare.body_com.numpy()[jaw]
        inertia = bare.body_inertia.numpy()[jaw]
        self.assertAlmostEqual(model.body_mass.numpy()[jaw], mass + 1.0)
        self.assertAlmostEqual(
            model.body_com.numpy()[jaw, 0], (mass * com[0] + tip[0]) / (mass + 1)
        )
        # Sphere about its centre plus both masses shifted to the combined centre.
        expected = (
            inertia[1][1] + 0.4 * radius**2 + mass / (mass + 1) * (tip[0] - com[0]) ** 2
        )
        self.assertAlmostEqual(
            model.body_inertia.numpy()[jaw, 1, 1], expected, places=8
        )
        self.assertAlmostEqual(
            model.body_mass.numpy()[model.body_label.index("hand")], 0.1
        )

    def test_stretched_pose_reaches(self):
        model = build(ARM, payload=0.5)
        model.joint_q.zero_()
        state = model.state()
        newton.eval_fk(model, model.joint_q, model.joint_qd, state)
        jaw = state.body_q.numpy()[-1][:3]
        self.assertAlmostEqual(jaw[0], ARM.reach - ARM.claw_tip[0], places=3)
        self.assertAlmostEqual(
            jaw[2],
            ARM.arm.shoulder_height
            + parts.assembly(ARM, mounted=True)[1][0].at[2]
            + ARM.links["elbow_hub"].end[2],
            places=3,
        )
