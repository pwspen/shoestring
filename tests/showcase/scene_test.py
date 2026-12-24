import unittest

import numpy as np
import warp as wp

from robot.robots.arm import ARM
from robot.showcase.scene import Scene
from robot.showcase.studio import camera


@unittest.skipUnless(ARM.split.enabled, "The showcase uses the split model")
class SceneTest(unittest.TestCase):
    def test_silhouettes_and_table_at_extreme_poses(self):
        with wp.ScopedDevice("cpu"):
            try:
                scene = Scene()
            except OSError as error:
                self.skipTest(f"no SO-101 model: {error}")
            leader = scene.owners.numpy() > scene.arm.model.body_count
            # Include the outgoing sweep, the open hand, high wrist loops
            # and the lowest point of the SO-101 handle.
            for t in (0, 2.5, 3.1, 4.5, 6.65, 7.5, 8.5, 10.2):
                with self.subTest(time=t):
                    scene.place(t)
                    points = scene.points.numpy()
                    self.assertAlmostEqual(float(points[leader, 2].min()), 0, places=5)
                    self.assertAlmostEqual(float(points[~leader, 2].min()), 0, places=5)
                    eye, front, right, up = camera(t)
                    q = points - eye
                    depth = np.einsum("ij,j->i", q, front) / (front @ front)
                    self.assertGreater(depth.min(), 0)
                    x = np.einsum("ij,j->i", q, right) / depth * 9 / 16
                    y = np.einsum("ij,j->i", q, up) / depth
                    self.assertLess(abs(x).max(), 0.98)
                    self.assertLess(abs(y).max(), 0.98)
                    self.assertLess(x[~leader].max(), x[leader].min())
