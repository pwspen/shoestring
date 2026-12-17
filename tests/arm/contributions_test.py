"""Check per-solid results against the benchmark's combined body tensors."""

import unittest

import numpy as np

from robot.arm import contributions, metrics, parts, rear, spec, stops


class ContributionsTest(unittest.TestCase):
    def test_mass_and_inertia_totals(self):
        standard = spec.load()
        for arm in (standard, rear.layout(standard)):
            model = metrics.Assembly(arm)
            rows = contributions.breakdown(model)
            self.assertAlmostEqual(sum(r["grams"] for r in rows), model.total * 1000)
            bank = [r for r in rows if r.get("group") == "Actuator bank"]
            if arm.bank.enabled:
                self.assertEqual({r["body"] for r in bank}, {"forearm"})
                self.assertEqual(
                    sum("STS3215" in r["part"] for r in bank), arm.bank.count
                )
                self.assertAlmostEqual(
                    sum(r["grams"] for r in bank), 1078.56, delta=0.01
                )
                self.assertAlmostEqual(
                    sum(r["Bent"][1] for r in bank), 0.437722, delta=1e-6
                )
            else:
                self.assertFalse(bank)
            fixed = [r for r in rows if r["body"] == parts.WORLD]
            self.assertAlmostEqual(
                sum(r["grams"] for r in fixed), (model.total - model.moving) * 1000
            )
            minimum = stops.cushions(arm)[2].commands[0]
            for pose, angle in (("Extended", minimum), ("Bent", 90)):
                np.testing.assert_allclose(
                    np.sum([r[pose] for r in rows], axis=0),
                    model.pose(angle, angle).diagonal(),
                    rtol=1e-12,
                )
                for row in fixed:
                    self.assertEqual(row[pose], [0, 0, 0])
