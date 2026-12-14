# pyright: reportOptionalMemberAccess=false, reportArgumentType=false
import unittest

import newton
import numpy as np

from robot.arm import parts, spec
from robot.arm.model import build

ARM = spec.load()
BODIES = parts.assembly(ARM)[0]


class ModelTest(unittest.TestCase):
    def test_layout(self):
        model = build(ARM)
        self.assertEqual(model.joint_dof_count, len(ARM.joints))
        self.assertEqual(model.body_count, len(ARM.joints))
        # One fused mesh per body and material, nothing else drawn.
        groups = sum(len({s.material for s in b}) for b in BODIES.values())
        self.assertEqual(model.shape_count, groups)
        for joint, mass in zip(ARM.joints, model.body_mass.numpy()):
            expected, _, _ = parts.mass_properties(BODIES[joint.link])
            self.assertAlmostEqual(mass, expected, places=3)

    def test_payload_is_a_solid_ball_at_the_moving_tip(self):
        model = build(ARM, payload=1.0)
        shape = model.shape_label.index("caption/1.0kg")
        jaw = model.body_label.index("jaw")
        self.assertEqual(model.shape_body.numpy()[shape], jaw)
        self.assertEqual(model.shape_type.numpy()[shape], newton.GeoType.SPHERE)
        radius = model.shape_scale.numpy()[shape, 0]
        self.assertAlmostEqual(radius, 0.025)
        tip = ARM.links["jaw"].end
        np.testing.assert_allclose(model.shape_transform.numpy()[shape, :3], tip)
        mass, com, inertia = parts.mass_properties(BODIES["jaw"])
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
        self.assertAlmostEqual(jaw[0], ARM.reach - ARM.links["jaw"].length, places=3)
        self.assertAlmostEqual(
            jaw[2], ARM.arm.shoulder_height + ARM.links["elbow_hub"].end[2], places=3
        )
