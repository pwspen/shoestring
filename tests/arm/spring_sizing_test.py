"""Check the ranked routes independently with the operating slide model."""

import unittest
from dataclasses import replace

import numpy as np

from robot.arm import balance, catalog, clearance, spec, workspace
from robot.arm import spring_sizing as sizing

ARM = spec.linkage(spec.load())  # original two-spring datum study


class SizingTest(unittest.TestCase):
    def test_screen_and_rank_both_drives(self):
        for index, axis in enumerate(sizing.axes(ARM)):
            options = sizing.search(ARM, axis)
            self.assertEqual(
                {axis.slide(t.design).spring.part for t in options},
                set(catalog.load().extensions),
            )
            scores = [t.residual for t in options]
            self.assertEqual(scores, sorted(scores))
            self.assertLess(scores[0], (5, 1.6)[index])
            for option in options:
                design = option.design
                slide = axis.slide(design)
                spring, short, long = list(balance.stock_ranges(design))[index]
                stock = spring.stock
                self.assertGreater(short.length, stock.free + stock.free_tolerance)
                self.assertLessEqual(long.length, stock.max_length)
                self.assertAlmostEqual(option.peak_n, stock.high_pull(long.length))
                self.assertLessEqual(option.peak_n, stock.max_load)
                self.assertGreater(slide.drive.max_rpm(option.screw_nm), 0)
                self.assertGreaterEqual(
                    min(clearance.balance_gaps(design).values()),
                    ARM.balance.trial_gap * 1000,
                )
                self.assertGreaterEqual(
                    min(clearance.roll_balance_gaps(design).values()),
                    ARM.balance.trial_gap * 1000,
                )
                # Rebuild the whole arm, then use the workspace solver's
                # independent guide sweep with finer height steps.
                updated = sizing.axes(design)[index]
                errors = []
                for q in np.radians(np.arange(axis.limits[0], axis.limits[1] + 1)):
                    low, high = workspace.travel(slide, q)
                    demand = updated.demand(q)
                    errors.append(max(0, low - demand, demand - high))
                self.assertAlmostEqual(max(errors), option.residual, delta=0.005)

    def test_targets_follow_mass_and_expose_unreachable_phase(self):
        lift, crank = sizing.axes(ARM)
        bare = replace(ARM, bank=replace(ARM.bank, enabled=False))
        old_lift, old_crank = sizing.axes(bare)
        rate, stroke, low, high, _ = sizing.requirement(ARM, lift)
        self.assertAlmostEqual(rate, 1815, delta=1)
        self.assertAlmostEqual(rate * stroke, high - low)
        self.assertAlmostEqual(
            rate / sizing.requirement(bare, old_lift)[0], lift.x / old_lift.x
        )
        self.assertAlmostEqual(old_crank.ideal_phase, 30.74, delta=0.01)
        self.assertAlmostEqual(crank.ideal_phase, 73.60, delta=0.01)
        self.assertLess(sizing.requirement(ARM, crank)[-1], 0)

    def test_no_fit_for_impossible_clearance_or_stalled_screw(self):
        axis = sizing.axes(ARM)[0]
        blocked = replace(ARM, balance=replace(ARM.balance, trial_gap=1))
        self.assertEqual(sizing.search(blocked, axis), [])
        slide = axis.slide(ARM)
        heights = slide.limits
        path = sizing.route(axis, slide, heights)
        stalled = replace(
            slide, drive=replace(slide.drive, torque_curve=((0, 0.001), (100, 0)))
        )
        self.assertFalse(
            list(sizing.trials(axis, ARM, stalled, heights, path, slide.spring.part))
        )
