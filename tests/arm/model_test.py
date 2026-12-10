# pyright: reportOptionalMemberAccess=false, reportArgumentType=false
import unittest

import newton

from robot.arm import params as p
from robot.arm.model import build


class ModelTest(unittest.TestCase):
    def test_layout(self):
        model = build()
        self.assertEqual(model.joint_dof_count, len(p.CHAIN))
        self.assertEqual(model.body_count, len(p.CHAIN))
        masses = model.body_mass.numpy()
        for (_, link), mass in zip(p.CHAIN, masses):
            self.assertAlmostEqual(mass, link.mass, places=3)

    def test_stretched_pose_reaches(self):
        model = build(payload=0.5)
        self.assertAlmostEqual(model.body_mass.numpy()[5], 0.1 + 0.5, places=3)
        model.joint_q.zero_()
        state = model.state()
        newton.eval_fk(model, model.joint_q, model.joint_qd, state)
        jaw = state.body_q.numpy()[-1][:3]
        self.assertAlmostEqual(jaw[0], p.REACH - 0.05, places=3)
        self.assertAlmostEqual(jaw[2], p.SHOULDER_HEIGHT, places=3)
