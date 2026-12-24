"""Print checks on the wearable cap after STL round-trip, in mm."""

import unittest
from io import BytesIO

import numpy as np
import trimesh

from robot.arm.finger.fingertip import fingertip


class FingertipTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh = trimesh.load_mesh(
            BytesIO(fingertip().export(file_type="stl")), file_type="stl"
        )

    def test_cuff_down(self):
        part = self.mesh
        self.assertTrue(part.is_volume)
        self.assertEqual(part.body_count, 1)
        np.testing.assert_allclose(part.bounds[:, 2], [0, 29])
        # No downward-facing slopes steeper than a 45 degree overhang.
        above_bed = part.triangles_center[:, 2] > 0
        self.assertGreaterEqual(part.face_normals[above_bed, 2].min(), -0.708)

    def test_bore_and_split(self):
        for z, radius, center in [(0.001, 10, 11.2), (15.999, 7.5, 7.2)]:
            (ring,) = self.mesh.section([0, 0, 1], [0, 0, z]).discrete
            # Left and right wall crossings at the widest part of the bore.
            hits = trimesh.intersections.plane_lines(
                [0, center, z], [0, 1, 0], np.array([ring[:-1], ring[1:]])
            )[0]
            np.testing.assert_allclose(
                sorted(hits[:, 0]),
                [-radius - 1.2, -radius, radius, radius + 1.2],
                atol=0.002,
            )
            self.assertGreaterEqual(abs(ring[ring[:, 1] > center, 0]).min(), 2.999)

    def test_spring_and_lip(self):
        for z in (20.5, 22.5):
            sections = self.mesh.section([0, 0, 1], [0, 0, z]).discrete
            pad, backing = sorted(sections, key=lambda p: p[:, 1].min())
            self.assertAlmostEqual(pad[:, 1].max(), 0.9, places=4)
            self.assertAlmostEqual(backing[:, 1].min() - pad[:, 1].max(), 3, places=4)
        (lip,) = self.mesh.section([0, 0, 1], [0, 0, 28.5]).discrete
        np.testing.assert_allclose(np.ptp(lip, axis=0), [13, 0.8, 0])
