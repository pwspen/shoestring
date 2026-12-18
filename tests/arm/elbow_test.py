"""Elbow fits, service access and the split between fixed and rotating mass."""

import math
import unittest
from dataclasses import replace
from unittest.mock import patch

import manifold3d as mf

from robot.arm import catalog, hubs, mesh, parts, sheet, spec

ARM = spec.load()
STOCK = catalog.load()


class ElbowTest(unittest.TestCase):
    def test_finished_bores_preserve_laser_pilots(self):
        sheets = parts.sheets(ARM)
        self.assertNotIn("A8", sheets)
        for name, diameter in (
            ("elbow_ear", 8),
            ("fork_ear", 16),
            ("fork_ear_tapped", 16),
        ):
            ear = sheets[name][1]
            h = ear.holes[0]
            self.assertAlmostEqual(h.diameter * 1000, diameter)
            self.assertAlmostEqual(h.pilot * 1000, diameter - 0.2)
            seat = sheet.dxf(ear).split("CIRCLE\n8\nREAM\n")[1]
            self.assertAlmostEqual(
                float(seat.split("\n40\n")[1].splitlines()[0]), diameter / 2 - 0.1
            )

    def test_turned_shaft_races_and_rings(self):
        bodies, _ = parts.assembly(ARM, closed=True)
        fixed = {s.name: s for s in bodies["upper_arm"]}
        fork = {s.name: s for s in bodies["elbow_hub"]}
        shaft = [
            s
            for n, s in fixed.items()
            if n.startswith(("elbow_axle", "elbow_groove", "elbow_land"))
        ]
        self.assertEqual(len(shaft), 5)
        expected = math.pi * (4**2 * 68.2 + 3.8**2 * 1.8)
        self.assertAlmostEqual(sum(s.volume for s in shaft) * 1e9, expected)
        for sign in "+-":
            inner = fixed["elbow_inner" + sign]
            outer = fork["fork_fork" + sign + "_bearing"]
            self.assertAlmostEqual(inner.at[1], outer.at[1])
            self.assertAlmostEqual(outer.size[1] - inner.size[0], 0.0001)
            self.assertAlmostEqual(inner.mass + outer.mass, STOCK.bearings["688"].mass)
            clip = fixed["elbow_retainer" + sign]
            shim = fixed["elbow_shim" + sign]
            self.assertAlmostEqual(
                abs(shim.at[1]) - shim.size[2] / 2, abs(inner.at[1]) + inner.size[2] / 2
            )
            self.assertAlmostEqual(
                abs(clip.at[1]) - clip.size[1] / 2 - abs(shim.at[1]) - shim.size[2] / 2,
                0.000125,
            )
            self.assertAlmostEqual(clip.mass, 0.000158)
            self.assertEqual(len(clip.sheet.sheet.holes), 2)
            self.assertAlmostEqual(
                mesh._solid(clip).volume() / clip.volume, 1, delta=0.01
            )

    def test_clip_access_from_both_sides_with_rods_off(self):
        bodies, _ = parts.assembly(ARM, closed=True)
        span = ARM.links["upper_arm"].length
        start = hubs.elbow_stack(ARM).groove_start
        # Sweep the plier nose straight to the inboard groove wall.
        # The centre stays open for the shaft. Both shims are in place.
        length = ARM.arm.elbow_span
        tool = mf.Manifold.cylinder(
            length, ARM.arm.elbow_tool / 2, quality=mesh.SEGMENTS
        )
        tool -= mf.Manifold.cylinder(
            length, STOCK.elbow_clip.shaft / 2, quality=mesh.SEGMENTS
        )
        tool = tool.translate((0, 0, start))
        for side in (-1, 1):
            sweep = tool.rotate((side * 90, 0, 0))
            for body, offset in (("upper_arm", -span), ("elbow_hub", 0)):
                for part in bodies[body]:
                    if part.name.startswith("elbow_retainer"):
                        continue
                    solid = mesh._solid(part).translate((offset, 0, 0))
                    self.assertLess((sweep ^ solid).volume(), 1e-12, (side, part.name))

    def test_exposure_play_and_access(self):
        s = hubs.elbow_stack(ARM)
        for actual, mm in (
            (s.land, 0.9),
            (s.insertion, 0.025),
            (s.play, 0.25),
            (s.thin_play, 0.35),
            (s.tool_gap, 0.5),
            (s.shim_margin, 0.25),
        ):
            self.assertAlmostEqual(actual * 1000, mm)
        for changes, reason in (
            ({"elbow_groove": 0.03405}, "groove obstructed"),
            ({"elbow_span": 0.069}, "retainers"),
            ({"elbow_tip": 0.0013}, "plier"),
            ({"elbow_tool": 0.016}, "plier"),
            ({"elbow_tool": 0.014}, "plier"),
            ({"elbow_reach": 0.0017}, "plier"),
            ({"elbow_span": 0.074, "elbow_groove": 0.0357}, "axial play"),
        ):
            with (
                self.subTest(changes=changes),
                self.assertRaisesRegex(spec.SpecError, reason),
            ):
                hubs.layout(replace(ARM, arm=replace(ARM.arm, **changes)))

    def test_wide_shim_can_hit_shield(self):
        wide = replace(STOCK, shims=STOCK.shims | {"elbow": STOCK.shims["s8"]})
        with (
            patch.object(catalog, "load", return_value=wide),
            self.assertRaisesRegex(spec.SpecError, "shield"),
        ):
            hubs.elbow_stack(ARM)
