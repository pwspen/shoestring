import csv
import itertools
import math
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from zipfile import ZipFile

import trimesh

from robot.arm import catalog, jig_mesh, tendon, tendon_rig
from robot.arm.spec import SpecError

MODEL = tendon.sensor()
RIG = tendon_rig.Rig(MODEL, catalog.load())


class TendonTest(unittest.TestCase):
    def test_length_and_work(self):
        # The ideal line's work must equal the change in spring energy, including
        # at the ends where the lateral motion of the roller matters most.
        samples = MODEL.sweep(1000)
        start, end = samples[0], samples[-1]
        self.assertAlmostEqual(math.degrees(end.angle - start.angle), 60)
        self.assertAlmostEqual(end.released * 1000, 9.971695, places=5)
        self.assertAlmostEqual(MODEL.read(0).gain, 1)
        self.assertAlmostEqual(MODEL.read(0).tension, 35.4)
        for a, b in itertools.pairwise(samples):
            dx = a.spring_length - b.spring_length
            average_force = MODEL.spring.rate * (
                MODEL.spring.free - (a.spring_length + b.spring_length) / 2
            )
            self.assertAlmostEqual(
                dx * average_force,
                (b.released - a.released) * (a.tension + b.tension) / 2,
                places=9,
            )

    def test_geometry_reaches_prints(self):
        other = replace(MODEL, design=replace(MODEL.design, offset=0.011, span=0.1))
        rig = replace(RIG, model=other)
        plate, cam, *_ = tendon_rig.plates(rig)
        self.assertEqual(plate.steps[1]["params"]["base"][0], -11)
        self.assertEqual(plate.steps[2]["params"]["base"][0], -50)
        self.assertAlmostEqual(jig_mesh.mesh(cam.steps).extents[0], 25)
        self.assertLess(other.limit, MODEL.limit)

    def test_stops_and_stock(self):
        with self.assertRaises(ValueError):
            MODEL.read(MODEL.limit + 0.01)
        for change in (
            {"stroke": 0.021},
            {"span": 0.049},
            {"preload": 120},
            {"counts": 0},
        ):
            with self.assertRaises(SpecError):
                replace(MODEL, design=replace(MODEL.design, **change))
        with self.assertRaises(SpecError):
            replace(
                RIG, model=replace(MODEL, spring=replace(MODEL.spring, outer=0.017))
            ).check()
        with self.assertRaisesRegex(SpecError, "bridge screw"):
            clash = replace(MODEL.design, offset=0.012, span=0.094)
            replace(RIG, model=replace(MODEL, design=clash)).check()
        short = replace(RIG.stock.shoulder_bolts["s5"], thread_length=0.007)
        with self.assertRaises(SpecError):
            replace(RIG, stock=replace(RIG.stock, shoulder_bolts={"s5": short})).check()

    def test_print_pack(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            archive = tendon_rig.write(root, RIG)
            with ZipFile(archive) as z:
                self.assertIsNone(z.testzip())
                self.assertIn("assembly.md", z.namelist())
            scene = trimesh.load_scene(root / "exploded.glb")
            self.assertEqual(len(scene.geometry), 23)
            self.assertAlmostEqual(scene.extents[0], 0.162)
            paths = list(root.glob("*.stl"))
            self.assertEqual(len(paths), 14)
            for path in paths:
                solid = trimesh.load(path)
                self.assertTrue(solid.is_volume, path)
                self.assertEqual(solid.body_count, 1)
                self.assertAlmostEqual(solid.bounds[0, 2], 0)
            # Independent SolidCraft B-rep volume. STL cylinders have 96 facets.
            self.assertAlmostEqual(
                trimesh.load(root / "backplate-x1.stl").volume, 154574.92, delta=4
            )
            with (root / "ideal.csv").open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 241)
            self.assertAlmostEqual(float(rows[120]["counts_from_level"]), 0)
            self.assertLess(max(float(row["N_per_count"]) for row in rows), 0.041)
