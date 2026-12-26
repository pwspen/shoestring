import unittest

import numpy as np
import warp as wp

from robot.robots.arm import ARM, ROBOT, ArmSim
from robot.robots.batch.simulation import JOINTS, Batch
from robot.sim import KP


@unittest.skipUnless(ARM.split.enabled and not ARM.integrated, "split arm only")
class BatchTest(unittest.TestCase):
    def test_motion_and_independence(self):
        device = "cuda" if wp.get_cuda_device_count() else "cpu"
        batch = Batch(4, device)
        self.assertEqual(batch.model.world_count, 4)
        self.assertEqual(batch.graph is not None, device == "cuda")
        ref = ArmSim(ROBOT, solver="lox")
        goals = np.tile([6.0, 42, 96, 15, 10, 4, 12, 12, 12], (4, 1))
        # Same initial commands except for the gain in the fourth world.
        for cycle in range(6):
            goals[:, 0] += 0.25
            if cycle == 1:
                goals[2] = [-18.0, 36, 87, -20, -5, -3, -10, 18, -10]
            batch.send(goals, kp=[KP, KP, KP, KP * 1.5])
            ref.send({k + ".pos": x for k, x in zip(JOINTS, goals[0], strict=True)})
            for count in (1, 9):
                batch.advance(count)
                for _ in range(count):
                    ref.step()
                forces = batch.forces.numpy()
                q = batch.q.numpy()
                if batch.steps == 1:
                    np.testing.assert_allclose(
                        forces[0], ref.control.joint_f.numpy(), atol=2e-5
                    )
                    self.assertAlmostEqual(forces[3, 0], 1.5 * forces[0, 0], places=4)
                # LOX reductions vary even between identical worlds.
                np.testing.assert_allclose(
                    forces[0], ref.control.joint_f.numpy(), atol=0.04
                )
                np.testing.assert_allclose(q[0], ref.state.joint_q.numpy(), atol=0.002)
                np.testing.assert_allclose(q[1], q[0], atol=0.002)
        self.assertLess(q[2, 0], 0)
        self.assertGreater(q[0, 0], 0)
        self.assertLess(q[2, 3], 0)
        self.assertGreater(q[0, 3], 0)
        with self.assertRaises(ValueError):
            batch.send(goals[:-1])
        with self.assertRaises(ValueError):
            batch.send(goals, kp=0)
