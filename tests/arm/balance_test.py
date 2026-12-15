import math
import unittest
from dataclasses import replace

from robot.arm import balance, catalog, clearance, hubs, parts, spec

ARM = spec.load()


class BalanceTest(unittest.TestCase):
    def test_pan_stack_and_screw_limits(self):
        mount = hubs.balance_mount(ARM)
        base = hubs.base_sheet(ARM, hubs.layout(ARM))
        self.assertEqual(len(base.holes), 8)
        self.assertEqual(mount.plate.holes[:8], base.holes)
        self.assertAlmostEqual(mount.bolt, 0.016)
        self.assertAlmostEqual(mount.engagement, 0.003887)
        self.assertIn(mount.plate.name, parts.sheets(ARM))
        self.assertAlmostEqual(mount.travel[1] - mount.travel[0], 0.210)
        self.assertAlmostEqual(mount.travel[1], 0.1995)
        self.assertEqual(catalog.load().adjuster.lead, 0.008)

    def test_prototype_mount_leaves_the_pan_grounded_and_clears_the_crank_line(self):
        bodies, hinges = parts.assembly(ARM, mounted=True)
        plate = hubs.balance_mount(ARM).plate
        base = hubs.layout(ARM).base_z
        boss = next(s for s in bodies["turret"] if s.name == "gim81080 boss")
        self.assertAlmostEqual(hinges[0].at[2], plate.thickness)
        self.assertAlmostEqual(boss.at[2] + boss.size[1] / 2 + plate.thickness, base)
        upper = {s.name: s for s in bodies["upper_arm"]}
        self.assertNotIn("shoulder_hardware0_nut", upper)
        self.assertAlmostEqual(upper["shoulder_hardware0_bolt"].size[1], 0.055)
        self.assertIn(
            (ARM.balance.lift_eye, 0),
            [h.at for h in upper["shoulder_strap+"].sheet.sheet.holes],
        )

    def test_virtual_work_of_cable_with_wrap(self):
        # Torque equals minus dU/dq. This catches a wrong contact point or
        # changing wrap angle omitted from an otherwise plausible tension.
        delta = 1e-6
        for slide in balance.slides(ARM):
            for h in slide.limits:
                slide.height = h
                for q in (-1.0, 0.0, 0.8, 1.8):
                    p = slide.pull(q)
                    derivative = (
                        slide.pull(q + delta).length - slide.pull(q - delta).length
                    ) / (2 * delta)
                    self.assertAlmostEqual(p.torque, -p.tension * derivative, places=6)
                    slide.height = h + delta
                    upper = slide.pull(q).length
                    slide.height = h - delta
                    lower = slide.pull(q).length
                    slide.height = h
                    self.assertAlmostEqual(
                        p.thrust - slide.frame.carriage_mass * 9.81,
                        p.tension * (upper - lower) / (2 * delta),
                        places=6,
                    )
                    self.assertAlmostEqual(
                        p.screw_torque * math.tau * slide.drive.efficiency,
                        p.thrust * slide.drive.lead,
                    )
            slide.spring = replace(slide.spring, cable=1.0)
            self.assertEqual(slide.pull(0).tension, 0)
            self.assertEqual(slide.pull(0).torque, 0)

    def test_load_envelope_and_residual_at_datum(self):
        shoulder, x, z = parts.gravity_moments(ARM, mounted=True)
        for slide, low, high, peak in zip(
            balance.slides(ARM), (-29, -98), (108, 93), (235, 121), strict=True
        ):
            for degree in range(low, high + 1):
                q = math.radians(degree)
                expected = (
                    shoulder * math.cos(q)
                    if low == -29
                    else x * math.cos(q) - z * math.sin(q)
                )
                self.assertAlmostEqual(
                    slide.pull(q).torque, expected, delta=0.08 if low == -29 else 0.006
                )
            for height in slide.limits:
                slide.height = height
                for degree in range(low, high + 1):
                    p = slide.pull(math.radians(degree))
                    self.assertGreater(p.tension, 0)
                    self.assertLess(p.tension, peak)
                    self.assertGreater(p.transfer, p.tangent)
                    self.assertLess(
                        slide.bottom + p.length,
                        slide.frame.return_height - slide.frame.pulley,
                    )

    def test_fixed_eyes_and_travel(self):
        mount = hubs.balance_mount(ARM)
        for slide in balance.slides(ARM):
            self.assertIn(
                (-ARM.balance.spring_back, slide.spring.lane),
                [h.at for h in mount.plate.holes],
            )
            self.assertAlmostEqual(
                slide.bottom + ARM.arm.shoulder_height,
                hubs.layout(ARM).base_z + ARM.balance.eye_height,
            )
            slide.command(slide.limits[1])
            slide.advance(5)
            self.assertEqual(slide.bottom, mount.spring_bottom)
        with self.assertRaisesRegex(spec.SpecError, "loses contact"):
            balance.slides(
                replace(ARM, balance=replace(ARM.balance, return_height=0.5))
            )

    def test_adjusted_torque_shape(self):
        # Fit a multiple of ideal gravity to the delivered torque at full assist.
        l, x, z = parts.gravity_moments(ARM, mounted=True)
        for slide, low, high, expected, error in zip(
            balance.slides(ARM),
            (-29, -98),
            (108, 93),
            (1.186, 1.191),
            (0.57, 0.10),
            strict=True,
        ):
            slide.height = slide.limits[1]
            angles = [math.radians(i) for i in range(low, high + 1)]
            pairs = [
                (
                    l * math.cos(q)
                    if low == -29
                    else x * math.cos(q) - z * math.sin(q),
                    slide.pull(q).torque,
                )
                for q in angles
            ]
            scale = sum(a * t for a, t in pairs) / sum(a * a for a, t in pairs)
            self.assertAlmostEqual(scale, expected, delta=0.002)
            self.assertLess(max(abs(t - scale * a) for a, t in pairs), error)

    def test_ring_clears_both_independent_slides_at_full_roll(self):
        gaps = clearance.roll_balance_gaps(ARM)
        for pair, gap in gaps.items():
            self.assertGreater(gap, 2.4 if pair.startswith("yoke ") else 3.5, pair)
        # Restore both the original 60 mm offset and the 250 mm station.
        link = ARM.links["forearm"]
        far = replace(
            link, parts=tuple(replace(p, at=(0.25, *p.at[1:])) for p in link.parts)
        )
        hub = replace(ARM.links["elbow_hub"], end=(0, 0, 0.06))
        old = replace(ARM, links=ARM.links | {"forearm": far, "elbow_hub": hub})
        self.assertLess(clearance.roll_balance_gaps(old)["lift diagonal"], 0)

    def test_lowered_tab_keeps_the_existing_hardware_floor(self):
        self.assertGreater(clearance.lift_tab_gap(ARM, -47), 15)
        self.assertGreater(clearance.lift_tab_gap(ARM, -29), 15)

    def test_cable_lanes_and_rear_supports(self):
        for pair, gap in clearance.balance_gaps(ARM).items():
            self.assertGreater(
                gap, 1.2 if "barrel" in pair or "cheek" in pair else 2, pair
            )
        original = replace(
            ARM, balance=replace(ARM.balance, lift_eye=ARM.arm.lift_anchor)
        )
        self.assertLess(
            clearance.balance_gaps(original)["lift line to journal plate"], 0
        )
