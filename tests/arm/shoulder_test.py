"""The split shoulder supports both spring routes on sleeved uprights."""

import unittest
from dataclasses import replace

from robot.arm import balance, cad, hubs, mesh, parts, spec, tripod
from robot.arm.split import check, shoulder


class ShoulderTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.load(split=True)
        cls.bodies, cls.hinges = tripod.assembly(cls.arm)
        cls.group = {p.name: p for p in cls.bodies["turret"]}

    def test_shared_shafts(self):
        for name in (
            "balance_plate",
            "balance_web+",
            "balance_web-",
            "lift_fixed_post",
            "crank_fixed_post",
            "rail_upper_axle",
            "rail_lower_axle",
        ):
            self.assertNotIn(name, self.group)
        self.assertIn("pan_pad", self.group)
        for key, (x, z) in zip(
            ("return", "anchor"), shoulder.axes(self.arm), strict=True
        ):
            shaft = self.group[key + "_axle"]
            self.assertAlmostEqual(shaft.at[0], x)
            self.assertAlmostEqual(shaft.at[2], z + self.arm.arm.shoulder_height)
            for name in ("lift0_rib", "lift1_rib", "crank_rib"):
                plate = self.group[name].sheet
                holes = [h for h in plate.sheet.holes if h.at == (x, z)]
                self.assertEqual(len(holes), 1)
                self.assertAlmostEqual(holes[0].diameter, 2 * shaft.size[0])
            for sign in ("+1", "-1"):
                post = self.group["upright" + sign]
                self.assertAlmostEqual(
                    abs(post.at[1] - shaft.at[1]) - post.size[1] / 2, shaft.size[2] / 2
                )
                self.assertIn(shaft.at[::2], [(x, z) for x, z, _ in post.cross_holes])
            lanes = {"lift0": 0.0287, "lift1": -0.0287, "crank": 0.057}
            for axis, lane in lanes.items():
                component = self.group[
                    axis + ("_return" if key == "return" else "_lug")
                ]
                self.assertAlmostEqual(component.at[1], lane)
                if key == "return":
                    self.assertAlmostEqual(component.size[1], shaft.size[0])
                    self.assertEqual(component.at[::2], shaft.at[::2])
                else:
                    self.assertEqual(component.sheet.origin, shaft.at[::2])
            # The -y rib sits inboard of its line, mirroring the +y one.
            for tag, sign in (("lift0", 1), ("lift1", -1)):
                rib = self.group[tag + "_rib"]
                self.assertLess(sign * rib.at[1], sign * lanes[tag])
        reference = parts.assembly(spec.load(), mounted=True)[0]["turret"]
        self.assertIn("balance_plate", {p.name for p in reference})

    def test_upright_and_drill_template(self):
        template = shoulder.drill_drawing(self.arm)
        for sign in ("+1", "-1"):
            tag = "upright" + sign
            post = self.group[tag]
            solid = mesh._solid(post)
            self.assertAlmostEqual(
                solid.volume(), post.volume, delta=post.volume * 0.0002
            )
            self.assertEqual(len(cad._solid_steps(tag, post, (0, 0, 0))), 6)
            self.assertEqual(len(post.cross_holes), 4)
            for i, ((x, z, r), hole) in enumerate(
                zip(post.cross_holes, template.holes, strict=True)
            ):
                sleeve = self.group[f"{tag}_sleeve{i}"]
                self.assertEqual(sleeve.at, (x, post.at[1], z))
                self.assertEqual(sleeve.size[2], post.size[1])
                self.assertLess(sleeve.size[0], r)
                self.assertAlmostEqual(hole.diameter, 2 * r)
                self.assertAlmostEqual(x - post.at[0] + post.size[0] / 2, hole.at[0])
                self.assertAlmostEqual(z - post.at[2] + post.size[2] / 2, hole.at[1])
            bridge = self.group["bridge_" + sign].sheet
            tab = self.group["side" + sign[0]].sheet
            self.assertEqual(bridge.sheet.holes[2].at, tab.sheet.holes[-2].at)
            self.assertEqual(bridge.sheet.holes[-1].at, tab.sheet.holes[-1].at)
            self.assertAlmostEqual(
                abs(bridge.centre[1] - tab.centre[1]),
                (bridge.sheet.thickness + tab.sheet.thickness) / 2,
            )

    def test_frame_intersections(self):
        solids = check.shapes(self.bodies["turret"])
        for i, (a, left) in enumerate(solids):
            for b, right in solids[i + 1 :]:
                if a.startswith(("upright", "bridge_", "side")) or b.startswith(
                    ("upright", "bridge_", "side")
                ):
                    self.assertLess((left ^ right).volume(), 1e-12, (a, b))

    def test_full_stroke_and_lift_clearances(self):
        turret = check.shapes(self.bodies["turret"])
        upper = check.shapes(self.bodies["upper_arm"])
        pose = check.frames(self.arm, self.hinges)["turret"]
        gaps, _ = check.shoulder_gaps(
            self.arm,
            self.bodies,
            self.hinges,
            upper,
            pose,
            check.transform(turret, pose),
        )
        for key, (gap, a, b) in gaps.items():
            self.assertGreater(gap, self.arm.balance.trial_gap, (key, a, b))
        for slide, (_, low, high) in zip(
            balance.slides(self.arm), balance.stock_ranges(self.arm), strict=True
        ):
            self.assertGreater(low.tension, 0)
            self.assertLess(
                slide.bottom + high.length + self.arm.balance.pulley,
                self.arm.balance.return_height,
            )
            self.assertLess(high.return_load, 2 * high.tension)

    def test_box_stays_compact(self):
        _, sheets, mass, inertia, rear = check.turret_metrics(self.arm)
        # Compare to the mounted two-spring deck and mast in f25d0e7.
        self.assertLess(sheets, 32)
        self.assertLess(mass, 4.488)
        self.assertLess(inertia, 0.05439)
        self.assertLess(rear, 0.1766)
        s = self.arm.split
        invalid = replace(
            self.arm, split=replace(s, shoulder=replace(s.shoulder, bottom=-0.22))
        )
        with self.assertRaises(spec.SpecError):
            hubs.balance_solids(invalid, hubs.balance_mount(invalid))
