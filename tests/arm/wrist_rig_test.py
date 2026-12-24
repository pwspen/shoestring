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
from robot.arm.wrist_rig import assembly, base, cassette, drive, route
from robot.arm.wrist_rig.__main__ import write


class WristRigTest(unittest.TestCase):
    def test_tower_and_tools(self):
        tower = base.tower()
        np.testing.assert_allclose(
            tower.bounding_box(), [-37.5, -37.5, 0, 37.5, 37.5, 150]
        )
        self.assertTrue((pin(0, 0, -1, 14.95, 152) ^ tower).is_empty())
        self.assertAlmostEqual(tower.min_gap(base.cell(), 2), 0.85, places=3)
        ring = pin(0, 0, 14, 24.95, 6) - pin(0, 0, 13, 15.05, 8)
        self.assertLess((ring - tower).volume(), 1e-6)
        self.assertTrue(
            ((tower ^ box(0, 0, 10, 60, 60, 10)) - pin(0, 0, 9, 25.05, 12)).is_empty()
        )
        # Check the nut insertion sweep including neighboring cheeks.
        cheek = base.raise_module(cassette.cheek(cassette.Hall()))
        for angle in range(30, 360, 60):
            path = base.hexagon(5.5, 143.5, 2.4)
            path = base.turn(
                (path.translate((20, 0, 0)) + path.translate((50, 0, 0))).hull(), angle
            )
            self.assertTrue((path ^ tower).is_empty())
            for side, sign in [(cheek, -30), (cheek.mirror((0, 1, 0)), 30)]:
                self.assertTrue((path ^ base.turn(side, angle + sign)).is_empty())
            pilot = base.turn(pin(20, 0, 141, 1.55, 10), angle)
            self.assertTrue((pilot ^ tower).is_empty())
            bottom = base.turn(pin(20, 0, 139, 1.55, 1), angle)
            self.assertLess((bottom - tower).volume(), 1e-6)

    def test_three_pairs_and_driver_access(self):
        backer, tower = base.support_plate(), base.tower()
        for angle in base.STATIONS:
            for y in (-4.85, 4.85):

                def tool(z, r, h, y=y, angle=angle):
                    return base.turn(pin(32.2, y, z, r, h), angle + base.CLOCK)

                self.assertTrue((tool(-10, 2.2, 17) ^ tower).is_empty())
                self.assertTrue((tool(-10, 2.2, 17) ^ backer).is_empty())
                land = tool(-6, 4, 11) - tool(-7, 2.3, 13)
                self.assertLess((land - tower - backer).volume(), 1e-6)
            beam = base.turn(base.cell(), angle)
            eye = base.turn(pin(hypot(32.2, 60.35), 0, 7, 1.9, 15), angle)
            self.assertTrue((eye ^ beam).is_empty())

    def test_flat_support_and_extension_ties(self):
        for extra in (False, True):
            frame = assembly.frame(extra)
            self.assertNotIn("foot", frame)
            self.assertNotIn("column", frame)
            plate = frame["second plate" if extra else "backer"]
            floor = -54 if extra else -12
            self.assertEqual(plate.bounding_box()[2], floor)
            self.assertGreater(plate.slice(floor + 0.1).area(), 2800)
            for angle in base.ALL if extra else base.STATIONS:
                for part in assembly.station(dict(base.load_stack()), angle).values():
                    self.assertGreaterEqual(part.bounding_box()[2], floor + 1)
            for angle in base.STATIONS:
                if not extra:
                    self.assertNotIn(f"tie {angle}", frame)
                    continue
                tie = frame[f"tie {angle}"]
                self.assertEqual(tie.bounding_box()[2], floor + 1)
                self.assertEqual(tie.bounding_box()[5], 11)
                nut = frame[f"anchor {angle}"]
                entry = (
                    nut
                    + nut.translate(
                        (
                            12 * np.cos(np.deg2rad(angle)),
                            12 * np.sin(np.deg2rad(angle)),
                            0,
                        )
                    )
                ).hull()
                self.assertLess((frame["tower"] ^ entry).volume(), 1e-5)
                self.assertTrue(
                    (
                        base.turn(pin(20, 0, floor - 1, 4.8, 6.9), angle) ^ plate
                    ).is_empty()
                )
        for y, z in base.MOUNTS:
            nut = base.radial_nut(y, z)
            entry = (nut + nut.translate((-17, 0, 0))).hull()
            self.assertLess((base.raise_module(entry) ^ frame["tower"]).volume(), 1e-5)

    def test_top_servo_access_and_tangent(self):
        parts = dict(drive.hardware())
        cradle = parts["cradle"]
        # Both heads sit flat and have driver access before installing the drum.
        for i, y in enumerate((60.35, 50.65)):
            axis = base.at_pair(pin(32.2, y, 26.7, 4, 75))
            self.assertTrue((cradle ^ axis).is_empty())
            seat = pin(32.2, y, 20.7, 4.5, 6) - pin(32.2, y, 20.6, 2.3, 7)
            self.assertLess((base.at_pair(seat) - cradle).volume(), 1e-6)
            screw = parts[f"cell screw {i}"]
            self.assertAlmostEqual(screw.bounding_box()[2], 16.7)
            self.assertLess((screw ^ base.cell()).volume(), 1e-5)
            self.assertGreater(parts["drum"].min_gap(screw, 10), 4)
        self.assertGreaterEqual(parts["drum"].bounding_box()[2], 31)
        np.testing.assert_allclose(
            parts["STS3215"].bounding_box()[2::3], [36.635, 61.365]
        )
        for name, offset in (("captured nut", (0, 0, 20)), ("STS3215", (55, 0, 0))):
            obj = parts[name]
            self.assertLess(
                ((obj + obj.translate(offset)).hull() ^ cradle).volume(), 1e-5
            )
        self.assertAlmostEqual(drive.tangent(2.125)[0], base.EYE)
        self.assertAlmostEqual(drive.tangent(2)[0], base.EYE - 0.4)
        self.assertAlmostEqual(drive.tangent(2.25)[0], base.EYE + 0.4)
        self.assertLess((parts["drum"] ^ assembly.wrap()).volume(), 1e-5)
        for drop in (0, 40):
            line = drive.lead(2.125, drop)
            self.assertAlmostEqual(line.bounding_box()[2], 49 - drop)
            self.assertAlmostEqual(line.bounding_box()[5], 83)
            self.assertGreater(line.bounding_box()[2], 20.7 - drop)
        rim = dict(cassette.fixed(cassette.Hall()))["38 rim"]
        self.assertAlmostEqual(cradle.min_gap(base.raise_module(rim), 5), 3)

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
            np.testing.assert_allclose(points[[0, -2, -1], 0], base.EYE)
            np.testing.assert_allclose(
                np.linalg.norm(np.diff(points, axis=0), axis=1).sum(),
                route.length(d) + 20,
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
                    len([n for n in pack.namelist() if n.endswith(".stl")]), 12
                )
                self.assertIn("cutaway.glb", pack.namelist())
                for removed in ("deck.stl", "strap.stl", "column.stl", "foot.stl"):
                    self.assertNotIn(removed, pack.namelist())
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
            self.assertAlmostEqual(scene.bounds[1, 1], 0.157)
            for angle in base.STATIONS:
                for name in ("line", "moving slider", "beam", "carrier", "spring"):
                    self.assertIn(f"{angle} {name}", scene.graph.nodes)
            six = trimesh.load_scene(folder / "six.glb")
            for view in (scene, six, bare):
                self.assertEqual(len(view.geometry), len(view.graph.nodes_geometry))
                self.assertNotIn("0 foot", view.graph.nodes)
                self.assertEqual("0 tie washer 0" in view.graph.nodes, view is six)
                self.assertAlmostEqual(
                    view.bounds[0, 1], -0.054 if view is six else -0.012
                )
            for angle in base.ALL:
                for n in (
                    "drum",
                    "cradle",
                    "STS3215",
                    "beam",
                    "moving slider",
                    "cell screw 0",
                    "cell screw 1",
                ):
                    name = f"{angle} {n}"
                    self.assertIn(name, six.graph.nodes)
                    self.assertEqual(name in scene.graph.nodes, angle in base.STATIONS)
            with (folder / "calibration.csv").open() as data:
                self.assertEqual(len(list(csv.DictReader(data))), 25)
