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
            pin(0, 0, 5, 18, 22).rotate((90, 0, 0)).translate((0, 0, winch.AXIS)),
        ]:
            self.assertTrue((mount ^ tool).is_empty())
        np.testing.assert_allclose(mount.bounding_box()[1:5:3], (-4, 55))
        case = box(0, winch.CASE[1] / 2, 10, *winch.CASE)
        sleeve = mount ^ box(0, 20, 10, 45, 80, 55)
        self.assertAlmostEqual(case.bounding_box()[4], sleeve.bounding_box()[4])
        parts = winch.keeper()
        for part in parts.values():
            self.assertLess(abs((part ^ mount).volume()), 1e-6)
            self.assertTrue((part ^ case).is_empty())
            self.assertTrue((part ^ box(0, 40, 29, 18, 20, 10)).is_empty())
        # Only the removable washer blocks extraction. The nut can stay.
        moving = case.translate((0, 2, 0))
        self.assertGreater((parts["retaining washer"] ^ moving).volume(), 10)
        self.assertTrue((parts["captured nut"] ^ moving).is_empty())
        nut_path = box(-25, 26.1, 18.5, 21, 3.2, 7)
        self.assertLess(abs((nut_path ^ mount).volume()), 1e-6)
        self.assertTrue((winch.keeper_pin(21.5, 2, 50) ^ mount).is_empty())
        self.assertTrue((winch.keeper_pin(36, 3.5, 45) ^ mount).is_empty())
        roof = box(0, 17, 55.8, 26, 26, 9.2)
        self.assertLess(abs((roof - mount).volume()), 1e-6)

    def test_washer_clamps_before_bottoming(self):
        mount = winch.mount()
        self.assertAlmostEqual(
            winch.keeper()["retaining washer"].bounding_box()[1], 34.8
        )
        for contact in (32, 34.8, 35):
            parts = winch.keeper(contact)
            washer = parts["retaining washer"]
            self.assertAlmostEqual(washer.bounding_box()[1], contact)
            travel = contact - 31.5
            self.assertTrue(
                (washer.translate((0, -travel + 0.01, 0)) ^ mount).is_empty()
            )
            self.assertGreater(
                (washer.translate((0, -travel - 0.01, 0)) ^ mount).volume(), 0.1
            )
            nut = parts["captured nut"]
            self.assertGreaterEqual(
                nut.bounding_box()[1], parts["M4x12"].bounding_box()[1]
            )
            self.assertGreaterEqual(31.5 - nut.bounding_box()[4], 3.5)

    def test_integrated_front_face(self):
        mount = winch.mount()
        face = box(0, -2, 10, 32, 4, 50)
        bore = pin(0, 0, -5, 12.51, 6).rotate((-90, 0, 0)).translate((0, 0, winch.AXIS))
        self.assertLess((face - bore - mount).volume(), 1e-6)
        horn = (
            pin(0, 0, -5, 9.975, 2.5).rotate((-90, 0, 0)).translate((0, 0, winch.AXIS))
        )
        self.assertTrue((horn ^ mount).is_empty())

    def test_flush_rib_slopes_and_inside_rounds(self):
        mount = winch.mount()
        for edge, direction in [(-4, 1), (55, -1)]:
            # Probe near both endpoints as well as the centre of the diagonal.
            for run in (0.25, 10.5, 20.75):
                z = 45.73 - 35.73 * run / 21
                x = -106 + run
                y = edge + direction * 0.1
                self.assertTrue((box(x, y, z + 0.1, 0.05, 0.2, 1) ^ mount).is_empty())
                self.assertLess(
                    (box(x, y, z - 0.2, 0.05, 0.2, 0.1) - mount).volume(), 1e-6
                )
            y = edge + direction * 6.5
            for root in [box(-96, y, 10, 2, 0.5, 0.8), box(-105.6, y, 25, 0.8, 0.5, 2)]:
                self.assertLess((root - mount).volume(), 1e-6)

    def test_clamps_and_roots(self):
        mount = winch.mount()
        np.testing.assert_allclose(mount.bounding_box()[0:4:3], (-118, 19.715))
        pad = box(-60, 15, 9, 38, 30, 1)
        self.assertTrue((pad - mount).is_empty())
        # At 1 mm above the floor R14 adds almost 9 mm of root width.
        self.assertTrue((box(-26.7, 18, 10, 8, 32, 1) - mount).is_empty())
        # Preserve the full pull wall except for the rear keeper and nut.
        wall = box(-17.7, 18, 11, 9.9, 32, 42)
        relief = box(-18, 26.5, 18.3, 10, 15, 7.4) + winch.keeper_pin(31.5, 10.01, 5)
        self.assertTrue((wall - relief - mount).is_empty())
        self.assertTrue((box(-13.5, 25.9, 18.5, 1.5, 3.6, 7) - mount).is_empty())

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

    def test_rear_step(self):
        foot = winch.foot()
        for x, y in [
            (-100, 55),
            (-70, 45 + np.sqrt(75)),
            (-60, 44.8 - np.sqrt(75)),
            (0, 34.8),
        ]:
            self.assertTrue((box(x, y + 0.1, 1, 0.02, 0.02, 8) ^ foot).is_empty())
            self.assertTrue((box(x, y - 0.1, 1, 0.02, 0.02, 8) - foot).is_empty())
        self.assertAlmostEqual(winch.SLOTS[-1] + 4, winch.TOWER_BACK)
        self.assertAlmostEqual(winch.SLOTS[-1] + 5 - 75.2 + 5, winch.LOAD_Y)

    def test_load_cell(self):
        tower = winch.pillar()
        self.assertAlmostEqual(winch.SLOT_HIGH - winch.SLOT_LOW, 15)
        self.assertAlmostEqual(winch.SLOTS[-1], 51)
        self.assertAlmostEqual(winch.SLOTS[-2], 41.3)
        for z in (winch.SLOT_LOW, winch.LOAD_Z, winch.SLOT_HIGH):
            for y in winch.SLOTS:
                bolt = pin(0, 0, 0, 2, 20).rotate((0, 90, 0)).translate((-119, y, z))
                self.assertTrue((tower ^ bolt).is_empty())
                # Bearing area for the 8 mm OD spacer and washer on each face.
                for x in (-118, -107):
                    ring = pin(0, 0, 0, 4, 1).rotate((0, 90, 0)).translate((x, y, z))
                    self.assertGreater((ring ^ tower).volume(), 14)
            for y in winch.SLOTS[1:]:
                end = y + 5
                length = end - (winch.LOAD_Y - 5)
                bar = box(
                    winch.LOAD_X - 6.35, end - length / 2, z - 6.35, 12.7, length, 12.7
                )
                self.assertTrue((tower ^ bar).is_empty())

    def test_slot_posts(self):
        tower = winch.pillar()
        for a, b in zip(winch.SLOTS[:-1], winch.SLOTS[1:], strict=True):
            self.assertAlmostEqual(b - a, 9.7)
            web = box(-112, (a + b) / 2, 50, 12, 5, 21)
            self.assertTrue((web - tower).is_empty())

    def test_spring_space(self):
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
