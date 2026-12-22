import tempfile
import unittest
from math import cos, pi, sin
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import trimesh

from robot.arm import winch
from robot.arm.bench_drive import box, pin


class Winch(unittest.TestCase):
    def test_horn_and_driver(self):
        drum = winch.drum()
        self.assertTrue((drum ^ pin(0, 0, -1, 3, 25)).is_empty())
        for angle in range(0, 360, 90):
            tool = pin(7, 0, -2, 1.5, 6) + pin(7, 0, 4, 2.75, 20)
            self.assertTrue((drum ^ tool.rotate((0, 0, angle))).is_empty())
        self.assertEqual(6 - winch.SEAT, 2)
        self.assertTrue((drum ^ pin(7, 0, 3, 2.75, 0.9)).volume() > 10)

    def test_rear_insertion_and_keeper(self):
        mount = winch.mount()
        for tool in [
            # Entire rear insertion path, including the bare output spline.
            box(0, 40, 10, 24.73, 80, 45.23),
            pin(0, 0, -4, 3, 84).rotate((-90, 0, 0)).translate((0, 0, winch.AXIS)),
            box(0, 40, 29, 22, 20, 10),
            pin(0, 0, 0, 18, 22).rotate((90, 0, 0)).translate((0, 0, winch.AXIS)),
        ]:
            self.assertTrue((mount ^ tool).is_empty())
        self.assertEqual(mount.bounding_box()[1:5:3], (-5, 49))
        case = box(0, 17.9, 10, *winch.CASE)
        parts = winch.keeper()
        for part in parts.values():
            self.assertLess(abs((part ^ mount).volume()), 1e-6)
            self.assertTrue((part ^ case).is_empty())
            self.assertTrue((part ^ box(0, 40, 29, 18, 20, 10)).is_empty())
        # Only the removable washer blocks extraction. The nut can stay.
        moving = case.translate((0, 2, 0))
        self.assertGreater((parts["retaining washer"] ^ moving).volume(), 10)
        self.assertTrue((parts["captured nut"] ^ moving).is_empty())
        nut_path = box(-25, 29.6, 18.5, 21, 3.2, 7)
        self.assertLess(abs((nut_path ^ mount).volume()), 1e-6)
        self.assertTrue((winch.keeper_pin(25.3, 2, 50) ^ mount).is_empty())
        self.assertTrue((winch.keeper_pin(36, 3.5, 45) ^ mount).is_empty())
        roof = box(0, 18, 55.8, 26, 26, 9.2)
        self.assertLess(abs((roof - mount).volume()), 1e-6)

    def test_clamps_and_roots(self):
        mount = winch.mount()
        for x in (-60, 36.5):
            pad = box(x, 15, 9, 22, 30, 1)
            self.assertTrue((pad - mount).is_empty())
        # At 1 mm above the floor R14 adds almost 9 mm of root width.
        self.assertTrue((box(-26.7, 18, 10, 8, 32, 1) - mount).is_empty())
        # Preserve the full pull wall except for the rear keeper and nut.
        wall = box(-17.7, 18, 11, 9.9, 32, 42)
        relief = box(-18, 28, 18.3, 10, 14, 7.4)
        self.assertTrue((wall - relief - mount).is_empty())
        self.assertTrue((box(-13.5, 29.4, 18.5, 1.5, 3.6, 7) - mount).is_empty())

    def test_tangent_and_lands(self):
        drum = winch.drum()
        self.assertGreater(winch.PITCH - 2.2, 0.9)
        for turns in np.linspace(1, 2.5, 13):
            angle, z = winch.path(turns)
            # Rotate the tangent with the drum and include the full cord radius.
            r = winch.RADIUS
            tangent = (
                pin(0, 0, 0, 1, 30)
                .rotate((-90, 0, 0))
                .translate((r, 0, z))
                .rotate((0, 0, angle * 180 / pi))
            )
            self.assertTrue((drum ^ tangent).is_empty())
            self.assertLess(winch.HORN_FACE - z + 1, -5)
            self.assertGreater(z, 5 + 1)
            self.assertLess(z, 17.5 - 1)
        angle, _ = winch.path(winch.NEUTRAL)
        self.assertAlmostEqual(cos(angle), 0)
        self.assertAlmostEqual(sin(angle), 1)

    def test_load_cell(self):
        tower = winch.pillar(webs=False)
        for length in (44, winch.EXAMPLE_LENGTH, 67):
            end = winch.LOAD_Y - 5 + length
            for y in (end - 5, end - 14.7):
                bolt = (
                    pin(0, 0, 0, 2, 20)
                    .rotate((0, 90, 0))
                    .translate((winch.WALL - 11, y, winch.LOAD_Z))
                )
                self.assertTrue((tower ^ bolt).is_empty())
                # A clear path beyond the end of the rail would also miss.
                self.assertLessEqual(winch.SLOT_START, y)
                self.assertLessEqual(y, winch.SLOT_END)
                washer = (
                    pin(0, 0, 0, 4, 1)
                    .rotate((0, 90, 0))
                    .translate((winch.WALL - 1, y, winch.LOAD_Z))
                )
                self.assertGreater((washer ^ tower).volume(), 12)
            # The beam and gauge area clear the tower and gussets.
            bar = box(
                winch.LOAD_X - 6.35,
                end - length / 2,
                winch.LOAD_Z - 6.35,
                12.7,
                length,
                12.7,
            )
            self.assertTrue((winch.mount() ^ bar).is_empty())
        self.assertGreater(-winch.LOAD_X - 18, 50.8 + 20)
        spring = (
            pin(0, 0, 0, 7, 51)
            .rotate((0, 90, 0))
            .translate((-80, winch.LOAD_Y, winch.LOAD_Z))
        )
        self.assertTrue((winch.mount() ^ spring).is_empty())

    def test_pack(self):
        with tempfile.TemporaryDirectory() as root:
            folder = Path(root)
            with ZipFile(winch.write(folder)) as pack:
                self.assertIsNone(pack.testzip())
                self.assertEqual(
                    set(pack.namelist()),
                    {"mount.stl", "drum.stl", "assembly.glb", "winch.md"},
                )
            for name in ("mount", "drum"):
                model = trimesh.load_mesh(folder / f"{name}.stl")
                self.assertTrue(model.is_volume)
                self.assertEqual(model.body_count, 1)
                self.assertAlmostEqual(model.bounds[0, 2], 0)
            view = trimesh.load_scene(folder / "assembly.glb")
            self.assertIn("cord", view.graph.nodes)
