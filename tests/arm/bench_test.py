import json
import tempfile
import unittest
from math import pi, sqrt
from pathlib import Path
from zipfile import ZipFile

import manifold3d as mf
import trimesh

from robot.arm import bench


def gauge(x, y, z, diameter, height):
    return mf.Manifold.cylinder(height, diameter / 2, quality=48).translate((x, y, z))


class BenchTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.parts = {p.name: p.solid for p in bench.parts()}

    def clear(self, name, tool):
        self.assertTrue((self.parts[name] ^ tool).is_empty(), name)

    def test_print_pack(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            with ZipFile(bench.write(folder)) as pack:
                self.assertIn("assembly.md", pack.namelist())
                self.assertEqual(
                    len(trimesh.load_scene(folder / "assembly.glb").geometry), 8
                )
                steps = json.loads(pack.read("fixture.json"))["commands"]
                self.assertEqual(
                    {
                        s["params"]["body_name"]
                        for s in steps
                        if s["params"].get("operation") == "new"
                    },
                    set(self.parts),
                )
                for name, solid in self.parts.items():
                    self.assertIn(name + ".stl", pack.namelist())
                    mesh = trimesh.load_mesh(folder / (name + ".stl"))
                    self.assertEqual(mesh.body_count, 1)
                    self.assertTrue(mesh.is_volume)
                    self.assertAlmostEqual(mesh.bounds[0, 2], 0)
                    self.assertAlmostEqual(mesh.volume, solid.volume(), delta=0.1)
                    if name.startswith("tie"):
                        self.assertLessEqual(mesh.extents[2], 38.1 / 2)

    def test_tube_split_and_cord(self):
        tube = gauge(0, 0, -60, 38.1, 120).rotate((0, 90, 0))
        for name in ("saddle", "cap", "tie-base", "tie-eye"):
            self.clear(name, tube)
            self.clear(name, mf.Manifold.cube((105, 70, 0.99), center=True))
        self.clear(
            "tie-eye",
            gauge(0, 0, -12, 7.9, 24).rotate((0, 90, 0)).translate((0, 0, 32)),
        )

    def test_output_and_housing(self):
        for pattern, length, stack in (
            (bench.MOTOR.output_holes, 12, bench.SEAT),
            (bench.MOTOR.housing_holes, 16, bench.PLATE),
        ):
            engagement = length - stack - bench.BOLT.washer[1] * 1000
            self.assertGreaterEqual(engagement, 3)
            self.assertLessEqual(engagement, 1000 * pattern.depth - 1)
        for x, y in bench.circle(6, 12.5):
            self.clear("saddle", gauge(x, y, -35, 3, 20))
            self.clear("saddle", gauge(x, y, -26.49, 7.2, 50))
        self.assertLess(
            -34 + bench.SEAT + sum((bench.BOLT.head[1], bench.BOLT.washer[1])) * 1000,
            -bench.BORE / 2,
        )
        for radius, phase, diameter in ((10.2, pi / 2, 4.1), (12.5, pi / 6, 6)):
            for x, y in bench.circle(3, radius, phase):
                self.clear("saddle", gauge(x, y, -35, diameter, 6))
        self.clear("stand", gauge(0, 0, -1, 60, 30))
        for x, y in bench.circle(8, 46, pi / 8):
            self.clear("stand", gauge(x, y, -1, 3, 14))
            self.clear("stand", gauge(x, y, 11.01, 8, 80))

    def test_clamp_stacks(self):
        washer = bench.BOLT.washer[1] * 1000
        flats, thickness = (v * 1000 for v in bench.BOLT.nut)
        for bottom, top, stations, length, seat in [
            ("saddle", "cap", [-35, 35], 40, -26),
            ("tie-base", "tie-eye", [0], 20, -6.5),
        ]:
            tip = bench.EAR + washer - length
            self.assertLess(tip, seat - thickness - 0.5)
            if bottom == "saddle":
                self.assertGreater(tip - bench.GAP, -bench.BACK - bench.PAD)
            for x in stations:
                for y in (-27, 27):
                    for name in (bottom, top):
                        self.clear(name, gauge(x, y, tip, 3, length))
                    self.clear(top, gauge(x, y, bench.EAR + 0.01, 7.2, 35))
                    nut = mf.CrossSection(
                        list(bench.circle(6, flats / sqrt(3)))
                    ).extrude(10)
                    self.clear(bottom, nut.translate((x, y, seat - 10.01)))
