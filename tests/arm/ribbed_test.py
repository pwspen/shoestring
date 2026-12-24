"""The ribbed variant has its own contact geometry and tendon passage."""

from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

import numpy as np
import trimesh

from robot.arm import spec
from robot.arm.paddle.model import Pose, Study
from robot.arm.paddle.ribbed import Fin, write


class RibbedTest(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fin = Fin(Study(spec.load(split=True)))

    def test_bore_and_stop(self):
        f = self.fin
        (_, cord, _), (_, stop, _) = f.line()
        self.assertAlmostEqual(np.linalg.norm(f.route[0]), f.pitch)
        self.assertAlmostEqual(f.route[0] @ (f.route[1] - f.route[0]), 0)
        for shape in f.shapes:
            self.assertGreater(shape.min_gap(cord, 0.001), 0.00038)
            self.assertAlmostEqual(shape.min_gap(stop, 0.001), 0)
            self.assertGreater((shape ^ stop.translate((-f.r.skin, 0, 0))).volume(), 0)
            # The knot envelope can leave sideways with the line removed.
            for z in np.linspace(0, f.s.f.lane, 6):
                self.assertLess((shape ^ stop.translate((0, 0, z))).volume(), 1e-12)

    def test_fork_separation_and_pinch(self):
        f = self.fin
        q = Pose(f.pinch, 0)
        self.assertAlmostEqual(f.half_gap(q.opening), 0)
        upper, lower = (f.s.frames(q, lane)[0].place(f.shapes[1]) for lane in (1, -1))
        self.assertAlmostEqual(upper.min_gap(lower, 0.01), 2 * f.s.arm.tripod.clearance)
        thumb = f.s.frames(q)[0].place(f.shapes[0])
        self.assertLess(thumb.min_gap(upper, 0.001), 0.00001)
        self.assertGreater(f.half_gap(0), 0)

    def test_channel_must_fit(self):
        a = self.fin.s.arm
        with self.assertRaises(spec.SpecError):
            Fin(
                Study(
                    replace(a, finger_trial=replace(a.finger_trial, lane=a.tendon.line))
                )
            )

    def test_checked_exports(self):
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            write(self.fin, folder)
            for name, count in (("pinch", 14), ("open", 14), ("inspection", 17)):
                model = trimesh.load_scene(folder / f"{name}.glb")
                self.assertEqual(len(model.geometry), count)
                self.assertTrue(all(m.is_volume for m in model.geometry.values()))
