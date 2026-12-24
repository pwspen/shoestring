"""Check the compliant hand independently of the installed split-pad hand."""

import unittest
from dataclasses import replace
from math import degrees, radians
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from robot.arm import spec, tool
from robot.arm.paddle import drive, export, geometry
from robot.arm.paddle.model import Pose, Study
from robot.arm.paddle.screen import Screen


class PaddleTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.s = Study(spec.load(split=True))
        cls.screen = Screen(cls.s)
        cls.poses = cls.s.poses()

    def test_advance_keeps_reach(self):
        s = self.s
        pinch = self.poses["pinch"]
        self.assertAlmostEqual(s.tip(pinch)[1], s.f.radius)
        self.assertAlmostEqual(s.span(), 0.14182, places=5)
        spans = []
        for d in s.p.sweep:
            other = Study(replace(s.arm, paddle=replace(s.p, advance=d)))
            np.testing.assert_allclose(other.tip(pinch), s.tip(pinch))
            spans.append(other.span())
        self.assertTrue(np.all(np.diff(spans) < 0))
        with self.assertRaises(spec.SpecError):
            Study(replace(s.arm, paddle=replace(s.p, advance=s.f.proximal)))

    def test_holes_and_palm_room(self):
        s = self.s
        frame, palm = self.screen.fixed
        self.assertEqual(len(tool.pattern(s.arm.tripod)), 5)
        for h in tool.pattern(s.arm.tripod):
            gauge = geometry.pin((0, 0, 0), h.diameter / 2, s.f.plate)
            gauge = gauge.rotate((0, 90, 0)).translate((s.face + s.f.plate / 2, *h.at))
            self.assertLess((frame ^ gauge).volume(), 1e-12)
        centre = palm ^ geometry.box(
            (s.p.cup[0], 0, 0), (s.p.cup[0], s.p.membrane, s.p.membrane)
        )
        self.assertAlmostEqual(centre.bounding_box()[0], s.p.cup[0] - s.p.membrane / 2)
        self.assertGreater(centre.bounding_box()[0] - s.face - s.f.plate, s.p.sag)
        self.assertGreater(min(self.screen.inlets()), s.arm.tripod.clearance)

    def test_two_dowel_contacts_per_digit(self):
        q = self.poses["wrap"]
        dowel = {k: m for k, m, _ in export.parts(self.screen, "wrap", q)}["dowel"]
        for lane in (0, 1, -1):
            digit = self.screen.branch(q, lane)
            for m in (digit[1], digit[-1]):
                self.assertLess(m.min_gap(dowel, 0.001), 0.00005)
                self.assertLess((m ^ dowel).volume(), 1e-12)

    def test_thumb_passage_and_old_fist_collision(self):
        s = self.s
        self.assertTrue(np.all(self.screen.clearances(s.fist) > 0.001))
        self.assertEqual(self.screen.clearances(Pose(s.lo, s.limit, s.spread))[1], 0)
        for a in np.linspace(0, 1, 8):
            q = Pose(
                a * s.fist.opening, s.pinch + a * (s.fist.bend - s.pinch), s.spread
            )
            self.assertGreater(self.screen.clearances(q)[0], 0.001)
        self.assertEqual(
            self.screen.clearances(replace(s.fist, spread=radians(s.f.splay)))[0], 0
        )

    def test_free_tip_and_equalizer(self):
        s = self.s
        blocked = self.poses["blocked"]
        self.assertEqual(self.screen.blocked(0), (0, 0))
        angle, shift = self.screen.blocked(s.spread)
        self.assertAlmostEqual(degrees(angle), 38.9, places=1)
        self.assertGreater(shift, 0.021)
        self.assertAlmostEqual(
            s.p.flex[0] / blocked.other - s.p.lever[0], s.arm.tripod.cord_bend
        )
        self.assertAlmostEqual(
            (drive.motion(s, blocked) - drive.motion(s, self.poses["spread"]))[1],
            s.p.lever[0] * angle / 2,
        )
        self.assertLess(abs(degrees(drive.free_bend(s, 0) - s.pinch)), 1)
        self.assertLess(drive.free_bend(s, s.fist.opening), s.fist.bend)
        self.assertTrue(
            np.all(
                drive.motion(s, s.fist) + s.arm.tripod.link_length / 2 < s.f.link_open
            )
        )

    def test_tendon_offsets(self):
        s = self.s
        for label, path in drive.offsets(s, s.fist):
            length = np.linalg.norm(np.diff(path, axis=0), axis=1).sum()
            if label.endswith("spread"):
                takeup = s.p.lateral[0] - length
                self.assertAlmostEqual(takeup, drive.motion(s, s.fist)[2], delta=1e-6)
            else:
                takeup = s.p.flex[0] - length
                self.assertAlmostEqual(takeup, s.p.lever[0] * s.fist.bend, delta=1e-6)

    def test_export(self):
        with TemporaryDirectory() as temp:
            folder = Path(temp)
            export.write(self.screen, folder)
            guides = trimesh.load_scene(folder / "guides.glb")
            self.assertEqual(len(guides.geometry), 16)
            self.assertTrue(all(m.is_volume for m in guides.geometry.values()))
            scene = trimesh.load_scene(folder / "poses.glb")
            self.assertEqual(len(scene.geometry), 8 * len(self.poses) + 1)
            for name, mesh in scene.geometry.items():
                self.assertTrue(mesh.is_volume, name)
