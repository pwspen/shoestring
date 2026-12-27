"""Hand-turn fixture registration, rear clearance and printable parts."""

import json
import tempfile
import unittest
from itertools import combinations
from pathlib import Path
from unittest.mock import patch
from zipfile import ZipFile

import trimesh

from robot.arm import encoder_fixture as fixture


class FixtureTest(unittest.TestCase):
    def test_axial_budget(self):
        for shoe, gap in zip(fixture.SHOES, (7.04, 6.44, 5.84), strict=True):
            row = fixture.check_fit(shoe)
            self.assertAlmostEqual(row["sensor_gap"], gap)
            self.assertGreater(row["boss_clearance"], 1.8)
            self.assertGreaterEqual(row["stud_clearance"], 0.5 - 1e-8)
            self.assertLess(row["thread_engagement"], fixture.PATTERN.depth * 1000)
        with self.assertRaisesRegex(ValueError, "screw tips"):
            fixture.check_fit(1.6)

    def test_hardware_and_mount(self):
        for shoe in fixture.SHOES:
            assembly = {
                item.name: item.solid
                for item, _ in [*fixture.prints(shoe), *fixture.hardware(shoe)]
            }
            for (a, left), (b, right) in combinations(assembly.items(), 2):
                self.assertLess((left ^ right).volume(), 1e-5, (shoe, a, b))
            for side in fixture.SIGNS:
                rail = assembly[f"Rail {side}"]
                support = assembly[f"Shoe {side}"]
                self.assertAlmostEqual(rail.min_gap(support, 1), 0)
                self.assertAlmostEqual(
                    support.min_gap(assembly["GIM8108 stationary envelope"], 1), 0
                )
                for sign in fixture.SIGNS:
                    toe = assembly[f"Keeper {side} {sign}"]
                    self.assertAlmostEqual(toe.min_gap(rail, 1), 0)
                    self.assertAlmostEqual(
                        toe.min_gap(assembly[f"Insulator {side} {sign}"], 1), 0
                    )
                    # Screw from above, no material blocking the tool or shank.
                    pilot = fixture.mf.Manifold.cylinder(40, 1.65).translate(
                        (side * fixture.BX, sign * fixture.BY, -10)
                    )
                    for body in (toe, rail, support):
                        self.assertLess((pilot ^ body).volume(), 1e-6)

    def test_pack(self):
        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.object(fixture, "ROOT", Path(tmp)),
        ):
            fixture.write()
            with ZipFile(Path(tmp) / "fixture.zip") as file:
                self.assertIsNone(file.testzip())
                for shoe in fixture.SHOES:
                    data = json.loads(file.read(f"{shoe:.1f}mm/assembly.json"))
                    commands = data["commands"]
                    self.assertFalse(
                        any(s["command"] == "file.insert_mesh" for s in commands)
                    )
                    names = [s["params"].get("body_name") for s in commands]
                    for item, _ in fixture.prints(shoe):
                        self.assertEqual(names.count(item.name), 1)
                for name, count in (("start", 8), ("adjust", 4)):
                    mesh = trimesh.load(Path(tmp) / f"{name}.stl")
                    self.assertTrue(mesh.is_volume)
                    self.assertEqual(mesh.body_count, count)
                    self.assertTrue((mesh.extents <= 180).all())
                    for item in mesh.split():
                        self.assertAlmostEqual(item.bounds[0, 2], 0)
