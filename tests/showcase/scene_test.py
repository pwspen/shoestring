import unittest

import numpy as np

from robot.play.twin import Twin
from robot.robots.arm import ARM, ROBOT, ArmSim
from robot.robots.robot import point
from robot.showcase.capture import crop
from robot.showcase.motion import HIGH, LEADER, LEADER_PAN_LIMIT, LOW, LOWERED, Routine
from robot.showcase.scene import FPS, FRAMES, camera


def vertices(model, poses):
    """Project the visual meshes, including the fixed base outside the joint tree."""
    parts = []
    for mesh, body, pose, scale in zip(
        model.shape_source,
        model.shape_body.numpy(),
        model.shape_transform.numpy(),
        model.shape_scale.numpy(),
        strict=True,
    ):
        local = point(pose, mesh.vertices * scale)
        parts.append(point(poses[body], local) if body >= 0 else local)
    return np.concatenate(parts)


class SceneTest(unittest.TestCase):
    def test_crop_preserves_resolution_and_aspect(self):
        for i in range(FRAMES):
            x0, y0, x1, y1 = crop((3008, 1692), i / FPS)
            self.assertGreaterEqual(y1 - y0, 1080)
            self.assertAlmostEqual((x1 - x0) / (y1 - y0), 16 / 9)
            self.assertAlmostEqual(x0 + x1, 3008)
            self.assertAlmostEqual(y0 + y1, 1692)

    @unittest.skipUnless(ARM.split.enabled, "The showcase uses the split model")
    def test_silhouettes_at_extreme_poses(self):
        try:
            twin = Twin(LEADER, pan_limit=LEADER_PAN_LIMIT)
        except OSError as error:
            self.skipTest(f"no SO-101 model: {error}")
        arm = ArmSim(ROBOT, solver="kinematic")
        routine = Routine({j.name: j.range for j in ROBOT.joints})
        reach = (0, 2.5, 3.1, 4.1, 4.5, 5.45, 6.7, 7.2, 7.5, 8.5)
        pivot = (8.9, 10.2, LOW, 11.7, HIGH, LOWERED, 15.3, 15.7)
        for t in (*reach, *pivot):
            with self.subTest(time=t):
                arm.send(routine(t))
                arm.pose()
                follower = vertices(arm.model, arm.state.body_q.numpy())
                pose = twin.pose(twin.from_sim(ROBOT, arm.goal))
                leader = vertices(twin.model, pose) + LEADER
                self.assertGreaterEqual(twin.extent(pose)[:, 2].min(), 0)
                eye, front, right, up = camera(t)
                q = np.vstack([follower, leader]) - eye
                depth = np.einsum("ij,j->i", q, front) / (front @ front)
                self.assertGreater(depth.min(), 0)
                x = np.einsum("ij,j->i", q, right) / depth * 9 / 16
                y = np.einsum("ij,j->i", q, up) / depth
                self.assertLess(abs(x).max(), 0.98)
                self.assertLess(abs(y).max(), 0.98)
                gap = x[len(follower) :].min() - x[: len(follower)].max()
                self.assertGreater(gap, 0.04)  # 2% of the picture width
