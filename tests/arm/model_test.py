# pyright: reportOptionalMemberAccess=false, reportArgumentType=false
import unittest

import newton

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

    def test_stretched_pose_reaches(self):
        model = build(ARM, payload=0.5)
        self.assertAlmostEqual(model.body_mass.numpy()[5], 0.1 + 0.5, places=3)
        model.joint_q.zero_()
        state = model.state()
        newton.eval_fk(model, model.joint_q, model.joint_qd, state)
        jaw = state.body_q.numpy()[-1][:3]
        self.assertAlmostEqual(jaw[0], ARM.reach - ARM.links["jaw"].length, places=3)
        self.assertAlmostEqual(
            jaw[2], ARM.arm.shoulder_height + ARM.links["elbow_hub"].end[2], places=3
        )
