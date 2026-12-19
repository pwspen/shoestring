import tempfile
import unittest
from itertools import product
from math import hypot
from pathlib import Path

import manifold3d as mf
import trimesh

from robot.arm.encoder_mount import STEPS, carrier, write


class EncoderMountTest(unittest.TestCase):
    def test_both_patterns_and_seats(self):
        for step in STEPS:
            body = carrier(step).solid
            for pitch, face in [(17, 3), (31, 3 + step)]:
                for x, y in product((-pitch / 2, pitch / 2), repeat=2):
                    # A straight M2 screw must pass, with a continuous annular seat.
                    screw = mf.Manifold.cylinder(10, 1).translate((x, y, -1))
                    self.assertTrue((body ^ screw).is_empty())
                    ring = mf.Manifold.cylinder(0.1, 2) - mf.Manifold.cylinder(0.1, 1.3)
                    self.assertTrue(
                        (ring.translate((x, y, face - 0.11)) - body).is_empty()
                    )
                    self.assertTrue(
                        (body ^ ring.translate((x, y, face + 0.01))).is_empty()
                    )
            # Check a 25 mm square board against all four raised feet.
            board = mf.Manifold.cube((25, 25, 1.6)).translate((-12.5, -12.5, 3.01))
            self.assertTrue((body ^ board).is_empty())
            self.assertLess(
                max(hypot(x, y) for x, y, _ in carrier(step).mesh().vertices), 39
            )

    def test_print_plate(self):
        with tempfile.TemporaryDirectory() as temp:
            mesh = trimesh.load_mesh(write(Path(temp)))
            left, right = sorted(
                mesh.split(only_watertight=False), key=lambda part: part.centroid[0]
            )
            self.assertGreater(right.bounds[0, 0] - left.bounds[1, 0], 6)
            for part, height in [(left, 5.4), (right, 6.2)]:
                self.assertTrue(part.is_volume)
                self.assertAlmostEqual(part.bounds[0, 2], 0)
                self.assertAlmostEqual(part.bounds[1, 2], height, places=5)
                self.assertEqual(part.euler_number, 2 - 2 * 9)
