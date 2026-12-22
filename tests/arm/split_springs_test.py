"""The fixed lines follow the bias load and the installed numbers match the fit."""

import math
import unittest
from dataclasses import replace

import numpy as np

from robot.arm import balance, spec
from robot.arm.split import check, springs


class SplitSpringsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.load(split=True)
        cls.groups = springs.groups(cls.arm)

    def test_groups_reproduce_the_measured_gravity(self):
        # The two single-angle groups sum to the drive gravity at any pose.
        lift, fore = self.groups
        for a, b in ((18, 18), (60, 120), (-20, 40)):
            measured = check.measures(self.arm, a, b)
            for kg, row in ((0, 0), (1, 1)):
                joint = measured["joint_hold"][row]
                upper = lift.demand(np.radians(a), kg)
                forearm = fore.demand(np.radians(a - b), kg)
                self.assertAlmostEqual(upper + forearm / 2 - forearm / 2, upper)
                self.assertAlmostEqual(joint[0] + joint[1], upper)
                self.assertAlmostEqual(-joint[1], forearm)

    def test_installed_lines_are_the_bias_fit(self):
        c = self.arm.split.counterweight
        for group in self.groups:
            installed = balance.slides(self.arm)[group.index].spring
            best = springs.fit(self.arm, group)
            self.assertAlmostEqual(best.cable, installed.cable, delta=0.00011)
            bias = c.bias[group.index]
            self.assertAlmostEqual(
                springs.residual(self.arm, group, bias), best.peak, places=3
            )
            # Lift is limited by the stock pull rating before reaching the
            # unconstrained optimum. The forearm still favours the bias.
            if group.index == 0:
                self.assertAlmostEqual(
                    springs.residual(self.arm, group, 0), 0.894, places=3
                )
            else:
                self.assertLess(best.peak, springs.residual(self.arm, group, 0))
            self.assertLess(best.peak, springs.residual(self.arm, group, 2 * bias))
            self.assertGreater(best.tension[0], 0)
            self.assertLess(best.tension[1], installed.max_load)
        lift, fore = self.groups
        # The 81 mm guide clears the strap with the smaller pair.
        self.assertAlmostEqual(springs.fit(self.arm, lift).peak, 1.306, places=3)
        # The former 58 mm eye exceeds the McMaster stroke at the assumed corners.
        with self.assertRaisesRegex(spec.SpecError, "no working line"):
            springs.fit(springs.geometry(self.arm, lift, 0.058, 0.078, 0), lift)
        pair, _, high = next(balance.stock_ranges(self.arm))
        self.assertAlmostEqual(
            (pair.max_load - pair.high_pull(high.length)) / pair.count, 1.055, places=3
        )
        margin = (pair.max_load - pair.high_pull(high.length)) / pair.count
        self.assertGreaterEqual(margin, c.load_reserve)
        # A shorter working line by one fit step would lose the reserve.
        self.assertLess(
            (pair.max_load - pair.high_pull(high.length + 0.0001)) / pair.count,
            c.load_reserve,
        )
        # The forearm line stays clear of the lift spacer sweep, which costs fit.
        self.assertLess(springs.fit(self.arm, fore).peak, 1.5)

    def test_twin_coils_double_the_group_and_keep_each_line_in_rating(self):
        lift = balance.slides(self.arm)[0]
        single = replace(lift, spring=replace(lift.spring, twins=()))
        for q in (-0.4, 0.0, 1.2):
            self.assertAlmostEqual(lift.pull(q).torque, 2 * single.pull(q).torque)
            self.assertAlmostEqual(lift.pull(q).tension, 2 * single.pull(q).tension)
        _, _, high = next(balance.stock_ranges(self.arm))
        self.assertLess(high.tension / lift.spring.count, lift.spring.stock.max_load)
        with self.assertRaisesRegex(spec.SpecError, "coincide"):
            balance.slides(
                replace(
                    self.arm,
                    balance=replace(
                        self.arm.balance,
                        lift=replace(self.arm.balance.lift, twins=(lift.spring.lane,)),
                    ),
                )
            )

    def test_geometry_screen_and_tie_loads(self):
        lift, _ = self.groups
        rows = springs.screen(self.arm, lift)
        self.assertGreater(len(rows), 10)
        self.assertLessEqual(rows[0][0], springs.fit(self.arm, lift).peak + 1e-9)
        trial = springs.geometry(self.arm, lift, 0.057, 0.085, 0.0)
        self.assertEqual(balance.slides(trial)[0].height, 0.085)
        loads = check.tie_loads(self.arm)
        self.assertAlmostEqual(
            loads["Upper tie total return load (N)"],
            sum(high.return_load for _, _, high in balance.stock_ranges(self.arm)),
        )
        self.assertAlmostEqual(loads["Upper tie deflection (mm)"], 0.368, places=3)
        self.assertLess(loads["Upright tip flex under transverse reaction (mm)"], 0.35)
        self.assertLess(loads["Bridge bearing from returns (MPa)"], 110)
        self.assertLess(loads["Upper tie bending stress (MPa)"], 200)
        self.assertTrue(math.isfinite(loads["Upper tie span between uprights (mm)"]))


if __name__ == "__main__":
    unittest.main()
