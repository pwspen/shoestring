"""Fit, tendon kinematics and printable exports for the isolated wrist bench."""

import csv
import itertools
import tempfile
import unittest
from math import hypot
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import trimesh

from robot.arm.bench_drive import box, pin
from robot.arm.wrist_rig import assembly, base, cassette, route
from robot.arm.wrist_rig.__main__ import write


class WristRigTest(unittest.TestCase):
    def test_tower_and_tools(self):
        tower = base.tower()
        np.testing.assert_allclose(
            tower.bounding_box(), [-37.5, -37.5, 0, 37.5, 37.5, 105]
        )
        self.assertTrue((pin(0, 0, -1, 14.95, 108) ^ tower).is_empty())
        self.assertAlmostEqual(tower.min_gap(base.cell(), 2), 0.85, places=3)
        ring = pin(0, 0, 10, 24.95, 10) - pin(0, 0, 9, 15.05, 12)
        self.assertLess((ring - tower).volume(), 1e-6)
        self.assertTrue(
            ((tower ^ box(0, 0, 10, 60, 60, 10)) - pin(0, 0, 9, 25.05, 12)).is_empty()
        )
        for angle in range(30, 360, 60):
            pilot = base.turn(pin(20, 0, 97.1, 2, 9), angle)
            self.assertTrue((pilot ^ tower).is_empty())
            bottom = base.turn(pin(20, 0, 96, 2, 1), angle)
            self.assertLess((bottom - tower).volume(), 1e-6)

    def test_three_pairs_and_driver_access(self):
        deck, backer, tower = base.deck(), base.backer(), base.tower()
        for angle in base.STATIONS:
            for y in (-4.85, 4.85):

                def tool(z, r, h, y=y, angle=angle):
                    return base.turn(pin(32.2, y, z, r, h), angle + base.CLOCK)

                self.assertTrue((tool(-50, 4.5, 39) ^ deck).is_empty())
                self.assertTrue((tool(-10, 2.2, 17) ^ tower).is_empty())
                self.assertTrue((tool(-10, 2.2, 17) ^ backer).is_empty())
                land = tool(-6, 4, 11) - tool(-7, 2.3, 13)
                self.assertLess((land - tower - backer).volume(), 1e-6)
            beam = base.turn(base.cell(), angle)
            for other in base.STATIONS:
                driver = base.turn(pin(31.75, 0, 10, 4, 104), other)
                self.assertTrue((driver ^ beam).is_empty())
            eye = base.turn(pin(hypot(32.2, 60.35), 0, 7, 1.9, 15), angle)
            self.assertTrue((eye ^ beam).is_empty())

    def test_adjustable_mount_and_stops(self):
        hall = cassette.Hall(pitch=30, disc=6, depth=3)
        cheek = cassette.cheek(hall)
        self.assertEqual(cheek.genus(), 13)
        # Continuous upper ligament above the capsule, including the inboard end.
        self.assertLess((box(54, 12, 92.6, 22, 4, 2) - cheek).volume(), 1e-6)
        for dz, dx in itertools.product((-15, 15), (-4, 4)):
            screw = cassette.axle(60 + dx, 65 + dz, 8, 1.25, 12)
            self.assertTrue((screw ^ cheek).is_empty())
        for x in (74, 77, 80, 73.9, 80.1):
            axle = cassette.axle(x, 65, 7, 2.5, 9)
            self.assertEqual((axle ^ cheek).volume() > 1e-5, not 74 <= x <= 80)
        with self.assertRaises(ValueError):
            cassette.Hall(depth=5).check()
        with self.assertRaises(ValueError):
            route.Spring(solid=15).check()
        with self.assertRaises(ValueError):
            assembly.check_pairs([(("one", cheek), ("two", cheek))])

    def test_virtual_work_and_tangents(self):
        spring = route.Spring()
        last = 0
        for d in np.linspace(0, 6, 25):
            _, length, force, ratio, line, payout = route.calibration(d, spring)
            self.assertAlmostEqual(force, 1.5 * (22 - length))
            self.assertGreater(line, last)
            last = line
            # The ratio also equals path shortening per mm of compression.
            delta = 1e-4
            gradient = (route.length(d - delta) - route.length(d + delta)) / (2 * delta)
            self.assertAlmostEqual(ratio, gradient, places=7)
            self.assertAlmostEqual(line * gradient, force, places=7)
            points = route.path(d)
            np.testing.assert_allclose(points[[0, 1, -2, -1], 0], base.EYE)
            np.testing.assert_allclose(
                np.linalg.norm(np.diff(points, axis=0), axis=1).sum(),
                route.length(d) + 31 + 20,
                atol=0.01,
            )
        self.assertAlmostEqual(last, 7.88947, places=4)
        self.assertAlmostEqual(payout, 9.0381, places=4)

    def test_pack_and_all_stations(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            with ZipFile(write(folder)) as pack:
                self.assertIsNone(pack.testzip())
                self.assertEqual(
                    len([n for n in pack.namelist() if n.endswith(".stl")]), 8
                )
                self.assertIn("cutaway.glb", pack.namelist())
                self.assertIn("wrist-rig.md", pack.namelist())
            for path in folder.glob("*.stl"):
                model = trimesh.load_mesh(path)
                self.assertTrue(model.is_volume)
                self.assertEqual(model.body_count, 1)
                self.assertAlmostEqual(model.bounds[0, 2], 0)
                self.assertLess(max(model.extents), 180)
            bare = trimesh.load_scene(folder / "bare.glb")
            self.assertIn("120 beam", bare.graph.nodes)
            self.assertNotIn("0 moving slider", bare.graph.nodes)
            scene = trimesh.load_scene(folder / "assembly.glb")
            self.assertAlmostEqual(scene.bounds[1, 1], 0.112)
            for angle in base.STATIONS:
                for name in ("line", "moving slider", "beam", "carrier", "spring"):
                    self.assertIn(f"{angle} {name}", scene.graph.nodes)
            with (folder / "calibration.csv").open() as data:
                self.assertEqual(len(list(csv.DictReader(data))), 25)
