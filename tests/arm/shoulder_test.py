"""The split shoulder supports both spring routes through the motor cheeks."""

import unittest
from dataclasses import replace

from robot.arm import balance, hubs, parts, spec, tripod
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
            for name in ("side+", "side-", "lift0_rib", "lift1_rib", "crank_rib"):
                plate = self.group[name].sheet
                holes = [h for h in plate.sheet.holes if h.at == (x, z)]
                self.assertEqual(len(holes), 1)
                if name.startswith("side"):
                    self.assertAlmostEqual(
                        abs(plate.centre[1] - shaft.at[1]) - plate.sheet.thickness / 2,
                        shaft.size[2] / 2,
                    )
                else:
                    self.assertAlmostEqual(holes[0].diameter, 2 * shaft.size[0])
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
