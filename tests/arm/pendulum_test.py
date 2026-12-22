"""Fit checks for the unpowered two-tube hinge."""

import io
import json
import unittest
from zipfile import ZipFile

import manifold3d as mf
import trimesh

from robot.arm import pendulum as p


def pin(diameter, start, length):
    return mf.Manifold.cylinder(length, diameter / 2, quality=128).translate(
        (0, 0, start)
    )


class HingeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.carrier = p.collar("lower").solid
        cls.anchor = p.collar("upper", True).solid

    def clear(self, part, gauge):
        self.assertLess(abs((part ^ gauge).volume()), 1e-6)

    def test_seats_access_and_fasteners(self):
        for part in [self.carrier, self.anchor]:
            self.clear(part, pin(38.1, -15, 30).rotate((0, 90, 0)))
            self.assertGreater(
                (part ^ pin(38.3, -15, 30).rotate((0, 90, 0))).volume(), 1
            )
            self.clear(part, pin(3, -10, 20).translate((0, p.SCREW_Y, 0)))
            for side in (-1, 1):
                self.clear(
                    part,
                    pin(7, 7.5, 15)
                    .translate((0, p.SCREW_Y, 0))
                    .rotate((0, 90 - 90 * side, 0)),
                )
        self.clear(self.carrier, pin(16, p.SEAT, 10))
        self.assertGreater((self.carrier ^ pin(16, p.SEAT - 0.3, 10)).volume(), 1)
        self.clear(self.carrier, pin(8, -30, 55))
        self.clear(self.anchor, pin(4, 20, 10))
        nut = mf.Manifold.cylinder(5, 7 / (3**0.5), quality=6).translate(
            (0, 0, p.POCKET - 5)
        )
        self.clear(self.anchor, nut)
        self.assertGreater((self.anchor ^ nut.translate((0, 0, 0.3))).volume(), 1)

    def test_parallel_planes_clear_at_every_angle(self):
        # Z bounds are invariant under rotation about the hinge. The joint
        # hardware crosses the gap only in the tested coaxial passages.
        high = self.carrier.bounding_box()[5]
        low = p.OFFSET - self.anchor.bounding_box()[5]
        self.assertAlmostEqual(low - high, 1.65)
        self.assertGreater(low, p.bench.clamp("cap", 100, 1).solid.bounding_box()[5])
        self.assertGreater(low, 19.05)
        self.assertAlmostEqual(p.REACH, 392.2)
        self.assertAlmostEqual(p.UPPER, 444.2)
        self.assertAlmostEqual(
            p.LAND + p.SHOULDER - p.SEAT - 2 * p.BEARING.width * 1000, p.SPACER
        )

    def test_fit_compensation(self):
        wider = p.collar("wide", bore=38.5)
        self.assertTrue(wider.mesh().is_volume)
        self.clear(wider.solid, pin(38.4, -15, 30).rotate((0, 90, 0)))

    def test_print_bundle(self):
        with ZipFile(io.BytesIO(p.kit())) as pack:
            stls = [name for name in pack.namelist() if name.endswith(".stl")]
            self.assertEqual(len(stls), 6)
            for name in stls:
                mesh = trimesh.load_mesh(io.BytesIO(pack.read(name)), file_type="stl")
                self.assertTrue(mesh.is_volume, name)
                self.assertEqual(mesh.body_count, 1)
                self.assertAlmostEqual(mesh.bounds[0, 2], 0, places=4)
            scene = trimesh.load_scene(
                io.BytesIO(pack.read("assembly.glb")), file_type="glb"
            )
            self.assertIn("Lower tube", scene.geometry)
            self.assertIn("Upper tube", scene.geometry)
            commands = json.loads(pack.read("hinge.json"))["commands"]
            self.assertEqual(sum("body_name" in c["params"] for c in commands), 3)
