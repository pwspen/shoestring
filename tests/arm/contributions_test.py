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
