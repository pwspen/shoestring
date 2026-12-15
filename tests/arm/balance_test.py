import math
import unittest
from dataclasses import replace

from robot.arm import balance, catalog, clearance, hubs, parts, spec

ARM = spec.load()


class BalanceTest(unittest.TestCase):
    def test_pan_stack_and_screw_limits(self):
        mount = hubs.balance_mount(ARM)
        base = hubs.base_sheet(ARM, hubs.layout(ARM))
        self.assertEqual(len(base.holes), 6)
        self.assertEqual(mount.plate.holes[:6], base.holes)
        self.assertAlmostEqual(mount.bolt, 0.016)
        self.assertAlmostEqual(mount.engagement, 0.003887)
        self.assertNotIn(mount.plate.name, parts.sheets(ARM))
        self.assertAlmostEqual(mount.travel[1] - mount.travel[0], 0.260)
        self.assertAlmostEqual(mount.travel[1], 0.2495)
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
            balance.slides(ARM), (-60, -108), (120, 105), (164, 83), strict=True
        ):
            for degree in range(low, high + 1):
                q = math.radians(degree)
                expected = (
                    shoulder * math.cos(q)
                    if low == -60
                    else x * math.cos(q) - z * math.sin(q)
                )
                self.assertAlmostEqual(slide.pull(q).torque, expected, delta=0.05)
            for height in slide.limits:
                slide.height = height
                for degree in range(low, high + 1):
                    p = slide.pull(math.radians(degree))
                    self.assertGreater(p.tension, 0)
                    self.assertLess(p.tension, peak)
                    self.assertLess(p.length, slide.frame.tail - slide.frame.pulley)

    def test_lowered_tab_keeps_the_existing_hardware_floor(self):
        self.assertGreater(clearance.lift_tab_gap(ARM, -47), 15)
        self.assertLess(clearance.lift_tab_gap(ARM, -60), 0)

    def test_cable_lanes_and_rear_supports(self):
        for pair, gap in clearance.balance_gaps(ARM).items():
            self.assertGreater(gap, 2, pair)
        original = replace(
            ARM, balance=replace(ARM.balance, lift_eye=ARM.arm.lift_anchor)
        )
        self.assertLess(
            clearance.balance_gaps(original)["lift line to journal plate"], 0
        )
