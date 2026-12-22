import math
import unittest
from dataclasses import replace
from itertools import pairwise

from robot.arm import capstan, hubs, lift_study, mesh, parts, spec


class LiftStudyTest(unittest.TestCase):
    def test_tracking_boundary(self):
        arm = spec.load(split=True)
        limit = arm.lift_study.fleet_limit
        for span in (0.130, 0.140):
            fit = lift_study.check(arm, span)
            self.assertGreater(fit.best_angle, limit)
            self.assertLess(fit.tolerance, 0)
        self.assertLess(lift_study.check(arm, 0.141).best_angle, limit)
        self.assertGreater(lift_study.check(arm, 0.256).stock_angle, limit)
        self.assertLess(lift_study.check(arm, 0.257).stock_angle, limit)

    def test_lane_limits_from_both_strands_at_full_travel(self):
        arm = spec.load(split=True)
        fit = lift_study.check(arm, 0.150)
        self.assertAlmostEqual(fit.lanes, 0.013563, places=6)
        self.assertAlmostEqual(fit.tolerance, 0.000134, places=6)
        for sign in (-1, 1):
            c = replace(
                arm.capstan,
                lift_span=fit.span,
                track=(fit.lanes + sign * fit.tolerance) / 2
                - (capstan.lift_track(arm.capstan) - arm.capstan.track),
            )
            trial = replace(arm, capstan=c)
            route = next(capstan.routes(trial))
            offsets = []
            for strand in (-1, 1):
                for end in (0, 1):
                    a, b = capstan.strand(trial, route, strand, end)
                    offsets.append(abs(a[1] - b[1]))
            angle = math.degrees(math.atan2(max(offsets), route.tangent))
            self.assertAlmostEqual(angle, arm.lift_study.fleet_limit)

    def test_mounting_datum_and_table(self):
        for split in (True, False):
            arm = spec.load(split=split)
            low = lift_study.check(arm, 0.150, 0.075)
            high = lift_study.check(arm, 0.150, 0.090)
            self.assertLess(low.datum, 0)
            self.assertGreater(low.table, 0)
            self.assertAlmostEqual(high.datum, 0.01215)
            self.assertAlmostEqual(high.table, 0.0185)
            gaps = (high.riser, high.floor, high.mount_gap, high.wheel_gap)
            self.assertGreater(min(gaps), 0)
            self.assertAlmostEqual(low.required_rise(0.010), 0.01285)
            self.assertEqual(high.required_rise(0.010), 0)
            for s in hubs.shoulder_motors(arm).solids:
                if s.name.startswith("lift_pinion_support"):
                    self.assertLess(
                        max(math.hypot(*p) for p in s.sheet.sheet.outline),
                        hubs.layout(arm).side_half,
                    )

    def test_installed_motor_and_pedestal(self):
        for split in (False, True):
            arm = spec.load(split=split)
            bodies, hinges = parts.assembly(arm, mounted=True)
            turret = {s.name: s for s in bodies["turret"]}
            fixed = {s.name: s for s in hubs.stationary(arm)}
            flange = fixed["pan_flange"]
            self.assertAlmostEqual(
                flange.at[2] + flange.size[2] / 2, arm.frame.pan_rise
            )
            pan = turret["gim81080"]
            self.assertAlmostEqual(
                hinges[0].at[2] + pan.at[2] - pan.size[1] / 2, arm.frame.pan_rise
            )
            self.assertAlmostEqual(hinges[0].at[2] + arm.arm.shoulder_height, 0.21485)
            motor = turret["lift_motor"]
            self.assertEqual(motor.at[0], 0)
            self.assertAlmostEqual(arm.arm.shoulder_height - motor.at[2], 0.150)
            self.assertAlmostEqual(turret["lift_capstan_pinion"].at[2], motor.at[2])
            # The split cheek ends at the bridge tab, clear of the upright.
            radius = hubs.layout(arm).side_half
            bounds = mesh._solid(turret["side+"]).bounding_box()
            self.assertAlmostEqual(bounds[3], radius)
            back = radius
            if split:
                box = arm.split.shoulder
                back = box.mount_back + box.margin
                self.assertLess(
                    mesh._solid(turret["upright+1"]).bounding_box()[3], bounds[0]
                )
            self.assertAlmostEqual(bounds[0], -back)
            self.assertGreater(min(lift_study.installed_gaps(arm).values()), 0)
            self.assertLess(
                next(capstan.routes(arm)).fleet,
                math.radians(arm.lift_study.fleet_limit),
            )
            self.assertAlmostEqual(2 * capstan.lift_track(arm.capstan), 0.0136)
            self.assertEqual(sum(k.startswith("lift_tie_shank") for k in turret), 4)
            # Axial projection bounds the stationary rails and flange at all pan angles.
            for name, s in turret.items():
                if name.startswith(
                    ("lift_pinion", "lift_motor", "lift_tie", "lift_mount", "side+")
                ):
                    bounds = mesh._solid(s).translate(hinges[0].at).bounding_box()
                    self.assertGreater(bounds[2], arm.lift_study.clearance, name)
                    self.assertGreater(bounds[1], flange.size[1] / 2, name)

    def test_vertical_tangents_and_outlets(self):
        arm = spec.load(split=True)
        c = arm.capstan
        route = next(capstan.routes(arm))
        centre = arm.arm.shoulder_height
        for sign in (-1, 1):
            start, end = capstan.strand(arm, route, sign)
            dx, dz = end[0] - start[0], end[2] - start[2]
            self.assertAlmostEqual(math.hypot(dx, dz), route.tangent)
            for (x, _, z), axis, r in (
                (start, centre - route.span, c.pinion),
                (end, centre, c.drum),
            ):
                self.assertAlmostEqual(math.hypot(x, z - axis), r)
                self.assertAlmostEqual(dx * x + dz * (z - axis), 0)
                self.assertLess(sign * x, 0)
        mid = sum(arm.joints[1].range) / 2
        drum = list(hubs.capstan_drum(arm, 1))
        for s in drum:
            if s.name.startswith("termination"):
                self.assertAlmostEqual(
                    math.degrees(math.atan2(s.at[2], s.at[0])) + mid, 90
                )
        # Both laminated journals run continuously through the bearings.
        stack = sorted(
            (s.at[1] - s.size[1] / 2, s.at[1] + s.size[1] / 2) for s in drum if s.sheet
        )
        for left, right in pairwise(stack):
            self.assertAlmostEqual(left[1], right[0])
        self.assertLess(stack[-1][1], hubs.layout(arm).lift_face)
