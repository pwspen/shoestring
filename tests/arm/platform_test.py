"""Fit and assembly order of the shared slot-6 base."""

import unittest
from dataclasses import replace
from itertools import combinations

import manifold3d as mf
import numpy as np

from robot.arm import catalog, hubs, mesh, platform, spec


class PlatformTest(unittest.TestCase):
    def test_four_equal_cuts_and_one_plate(self):
        for split in (False, True):
            arm = spec.load(split=split)
            fixed = hubs.stationary(arm)
            profiles = [s for s in fixed if s.name.startswith(("pan_rail", "pan_post"))]
            self.assertEqual(len(profiles), 4)
            for s in profiles:
                self.assertAlmostEqual(s.sheet.sheet.thickness, 0.070)
                self.assertAlmostEqual(
                    s.mass, 0.070 * catalog.load().extrusion.kg_per_m
                )
            sheets = [s for s in fixed if s.sheet and s.sheet.sheet.stock]
            self.assertEqual([s.name for s in sheets], ["pan_flange"])
            flange = sheets[0]
            bottom = min(mesh._solid(s).bounding_box()[2] for s in fixed)
            self.assertAlmostEqual(
                mesh._solid(flange).bounding_box()[5] - bottom, 0.09635
            )
            cores = {
                s.sheet.to_link(h.at)[:2]
                for s in profiles
                if s.name.startswith("pan_post")
                for h in s.sheet.sheet.holes
            }
            sinks = {h.at for h in flange.sheet.sheet.holes if "Countersink" in h.note}
            self.assertEqual(cores, sinks)
            self.assertEqual(len(cores), 4)
            for part in mesh.meshes(arm, fixed):
                self.assertGreater(part.volume, 0)
                self.assertLessEqual(
                    np.linalg.norm(part.vertices[:, :2], axis=1).max(),
                    platform.radius(arm) + 1e-7,
                )

    def test_post_and_bracket_fit_and_motor_access(self):
        arm = spec.load(split=True)
        fixed = hubs.stationary(arm)
        shapes = {s.name: mesh._solid(s) for s in fixed}
        for a, b in combinations(shapes, 2):
            # M5 shanks enter the tapped core at its minor diameter.
            if {a[:8], b[:8]} == {"pan_flat", "pan_post"}:
                continue
            self.assertLess((shapes[a] ^ shapes[b]).volume(), 1e-12, (a, b))
        flange = next(s for s in fixed if s.name == "pan_flange")
        driver = mf.Manifold.cylinder(
            arm.frame.pan_rise, catalog.load().bolts["m3"].head[0] / 2
        )
        blocked = 0
        for hole in flange.sheet.sheet.holes:
            if hole.note:
                continue
            path = driver.translate((*hole.at, -hubs.layout(arm).t))
            for name, body in shapes.items():
                if name.startswith("pan_post"):
                    self.assertLess((body ^ path).volume(), 1e-12)
                if name.startswith("pan_rail") and (body ^ path).volume() > 1e-12:
                    blocked += 1
        self.assertEqual(blocked, 4)

    def test_reject_unsupported_angles_and_rails_in_pan_sweep(self):
        arm = spec.load()
        for length in (0.050, 0.100):
            with self.assertRaises(spec.SpecError):
                hubs.stationary(
                    replace(arm, frame=replace(arm.frame, rail_length=length))
                )
        archived = hubs.stationary(spec.linkage(arm))
        self.assertEqual([s.name for s in archived], ["plate"])
        self.assertAlmostEqual(archived[0].sheet.sheet.disc, 0.200)
