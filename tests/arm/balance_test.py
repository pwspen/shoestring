import math
import unittest
from dataclasses import replace

from robot.arm import balance, catalog, clearance, hubs, parts, spec

ARM = spec.linkage(spec.load())  # original two-spring datum study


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
        shoulder = hubs.layout(ARM).shoulder
        self.assertAlmostEqual(shoulder.bolt, 0.055)
        self.assertAlmostEqual(
            upper["shoulder_hardware0_bolt"].size[1],
            shoulder.head_face + ARM.tube.outer / 2,
        )
        self.assertAlmostEqual(shoulder.engagement(ARM.tube.outer / 2), 0.0042)
        self.assertNotIn("shoulder_hardware0_flange", upper)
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
            balance.slides(ARM), (-29, -98), (108, 93), (250, 165), strict=True
        ):
            errors = []
            for degree in range(low, high + 1):
                q = math.radians(degree)
                expected = (
                    shoulder * math.cos(q)
                    if low == -29
                    else x * math.cos(q) - z * math.sin(q)
                )
                errors.append(abs(slide.pull(q).torque - expected))
            self.assertAlmostEqual(
                max(errors), 3.489 if low == -29 else 1.163, delta=0.001
            )
            for height in slide.limits:
                slide.height = height
                for degree in range(low, high + 1):
                    p = slide.pull(math.radians(degree))
                    self.assertGreater(p.tension, 0)
                    self.assertLess(p.tension, peak)
                    self.assertLess(p.tension, slide.spring.stock.max_load)
                    self.assertLess(p.length, slide.spring.stock.max_length)
                    self.assertGreater(p.transfer, p.tangent)
                    self.assertLess(
                        slide.bottom + p.length,
                        slide.frame.return_height - slide.frame.pulley,
                    )

    def test_crank_preload_and_empty_horizontal_trim(self):
        _, crank = balance.slides(ARM)
        # The shortest cable run is directly above the pivot at minimum height.
        shortest = crank.pull(math.pi / 2 - crank.phase, crank.limits[0])
        self.assertAlmostEqual(
            shortest.length - crank.spring.free, 0.00401, delta=0.00001
        )
        self.assertGreater(shortest.tension, 22.4)
        _, demand, _ = parts.gravity_moments(ARM, mounted=True)
        # The bank counterweights the hand. Even minimum assist is excessive.
        self.assertAlmostEqual(demand, 0.551, delta=0.001)
        crank.height = crank.limits[1]
        for _ in range(200):
            crank.trim(0.01, 0, 0, demand - crank.pull(0).torque)
            crank.advance(0.01, 0)
        self.assertEqual(crank.height, crank.limits[0])
        self.assertAlmostEqual(crank.pull(0).torque - demand, 0.898, delta=0.001)

    def test_stock_tolerances_and_cable_adjustment(self):
        for s, low, high in balance.stock_ranges(ARM):
            stock = s.stock
            self.assertGreater(low.length, stock.free + stock.free_tolerance)
            self.assertLess(high.length, stock.max_length)
            self.assertLess(high.tension, stock.max_load)
            self.assertLess(stock.high_pull(high.length), stock.max_load)
            for sign in (-1, 1):
                free = stock.free + sign * stock.free_tolerance
                rate = stock.rate + stock.rate_tolerance
                extra = balance.cable_allowance(
                    s, low, high, free=free, initial=stock.initial, rate=rate
                )
                self.assertLess(extra, 0.016)
                self.assertGreater(low.length - extra, free)
                peak = stock.initial + rate * (high.length - free - extra)
                self.assertLess(peak, stock.max_load)
                self.assertEqual(extra, 0)
            if s == ARM.balance.lift:
                # A measured spring stiffer than the assumed +10% needs trim.
                rate = stock.rate * 1.12
                free = stock.free - stock.free_tolerance
                extra = balance.cable_allowance(
                    s, low, high, free=free, initial=stock.initial, rate=rate
                )
                self.assertGreater(extra, 0)
                self.assertAlmostEqual(
                    stock.initial + rate * (high.length - free - extra), high.tension
                )
            with self.assertRaisesRegex(spec.SpecError, "maintain preload"):
                balance.cable_allowance(
                    s,
                    low,
                    high,
                    free=low.length,
                    initial=stock.initial,
                    rate=stock.rate,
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
            slide.advance(5, 0)
            self.assertEqual(slide.bottom, mount.spring_bottom)
        with self.assertRaisesRegex(spec.SpecError, "loses contact"):
            balance.slides(
                replace(ARM, balance=replace(ARM.balance, return_height=0.5))
            )

    def test_stepper_slows_stalls_and_can_back_down(self):
        slide, _ = balance.slides(ARM)
        drive = slide.drive
        self.assertAlmostEqual(drive.max_rpm(0.35), 150)
        self.assertEqual(drive.max_rpm(0.45), 0)
        self.assertEqual(drive.max_rpm(0.5), 0)
        with self.assertRaises(spec.SpecError):
            replace(drive, torque_curve=((0, 0.4), (200, 0.5), (300, 0)))

        slide.command(slide.limits[1])
        slide.advance(0.01, -0.5)
        self.assertAlmostEqual(slide.rpm, 300)
        self.assertFalse(slide.limited)
        # Use a weaker motor curve to exercise limiting within rated travel.
        slide.drive = replace(drive, torque_curve=((0, 0.30), (300, 0.12), (600, 0)))
        slide.height = slide.limits[1] - 0.004
        slide.advance(0.01, -0.5)
        self.assertTrue(slide.limited)
        self.assertTrue(0 < slide.rpm < 300)
        slide.drive = replace(drive, torque_curve=((0, 0.15), (300, 0)))
        stalled = slide.height
        slide.advance(1, -0.5)
        self.assertTrue(slide.limited)
        self.assertEqual(slide.rpm, 0)
        self.assertEqual(slide.height, stalled)
        slide.command(slide.limits[0])
        slide.advance(0.1, -0.5)
        self.assertTrue(-300 <= slide.rpm < 0)
        self.assertLess(slide.height, stalled)

    def test_trim_ignores_bursts_motion_and_poor_leverage(self):
        slide, _ = balance.slides(ARM)
        window = slide.frame.trim_window
        slide.trim(window / 2, 0, 0, 5)
        slide.trim(window, 0, 0, 0.01)
        self.assertEqual(slide.target, slide.height)
        slide.trim(window, math.pi / 2, 0, 5)
        self.assertEqual(slide.target, slide.height)
        slide.trim(window, 0, 0, 5)
        self.assertGreater(slide.target, slide.height)
        slide.trim(window, 0, -1, 5)
        self.assertEqual(slide.target, slide.height)

    def test_negative_crank_effort_raises_guide_past_vertical(self):
        _, crank = balance.slides(ARM)
        crank.height = crank.target = sum(crank.limits) / 2
        crank.trim(crank.frame.trim_window, 1.5, 0, -1)
        self.assertGreater(crank.target, crank.height)
        self.assertLess(crank.pull(1.5, crank.target).torque, crank.pull(1.5).torque)

    def test_trim_tracks_load_and_releases_on_unloading(self):
        for slide, angle in zip(balance.slides(ARM), (0, -1), strict=True):
            for wanted in (slide.limits[1] - 0.005, ARM.arm.post):
                load = slide.pull(angle, wanted).torque
                for _ in range(250):
                    effort = load - slide.pull(angle).torque
                    slide.trim(0.01, angle, 0, effort)
                    slide.advance(0.01, angle)
                self.assertAlmostEqual(
                    slide.pull(angle).torque, load, delta=slide.frame.trim_deadband
                )
                self.assertAlmostEqual(slide.height, wanted, delta=0.02)

    def test_adjusted_torque_shape(self):
        # Fit a multiple of ideal gravity to the delivered torque at full assist.
        l, x, z = parts.gravity_moments(ARM, mounted=True)
        lift_max = ARM.joints[ARM.index["shoulder_lift"]].range[1]
        fold_min = ARM.joints[ARM.index["elbow_flex"]].range[0]
        for slide, low, high, expected, error in zip(
            balance.slides(ARM),
            (-29, -98),
            (int(lift_max), int(lift_max - fold_min)),
            (0.793, 1.721),
            (0.632, 1.866),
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
            self.assertAlmostEqual(
                max(abs(t - scale * a) for a, t in pairs), error, delta=0.002
            )

    def test_ring_clears_both_independent_slides_at_full_roll(self):
        gaps = clearance.roll_balance_gaps(ARM)
        for pair, gap in gaps.items():
            self.assertGreater(gap, 2.4 if pair.startswith("yoke ") else 3.5, pair)
        # Restore both the original 60 mm offset and the 275 mm station.
        link = ARM.links["forearm"]
        far = replace(
            link,
            parts=tuple(replace(p, at=(0.275, *p.at[1:])) for p in ARM.rear.mockups),
        )
        hub = replace(ARM.links["elbow_hub"], end=(0, 0, 0.06))
        old = replace(
            ARM,
            balance=replace(ARM.balance, lift=replace(ARM.balance.lift, maximum=0.199)),
            links=ARM.links | {"forearm": far, "elbow_hub": hub},
        )
        self.assertLess(clearance.roll_balance_gaps(old)["lift diagonal"], 0)

    def test_lowered_tab_keeps_the_existing_hardware_floor(self):
        self.assertGreater(clearance.lift_tab_gap(ARM, -47), 15)
        self.assertGreater(clearance.lift_tab_gap(ARM, -29), 15)

    def test_cable_lanes_and_rear_supports(self):
        gaps = clearance.balance_gaps(ARM)
        self.assertAlmostEqual(gaps["crank line to strap"], 2.3)
        self.assertAlmostEqual(gaps["crank line to shoulder screw tip"], 4.45)
        for pair, gap in gaps.items():
            self.assertGreater(gap, 1.2 if "cheek" in pair else 2, pair)
        original = replace(
            ARM, balance=replace(ARM.balance, lift_eye=ARM.arm.lift_anchor)
        )
        self.assertLess(
            clearance.balance_gaps(original)["lift line to journal plate"], 0
        )
