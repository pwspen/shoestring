import math
import unittest
from dataclasses import replace

from robot.arm import capstan, hubs, lift_study, spec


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
                track=(fit.lanes + sign * fit.tolerance) / 2,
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

    def test_fixed_disc_and_table(self):
        for split in (True, False):
            arm = spec.load(split=split)
            low = lift_study.check(arm, 0.150, 0.075)
            high = lift_study.check(arm, 0.150, 0.090)
            self.assertLess(low.plate, 0)
            self.assertGreater(low.table, 0)
            self.assertAlmostEqual(high.plate, 0.01215)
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
