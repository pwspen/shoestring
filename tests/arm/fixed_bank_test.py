"""Fixed-servo study regressions, independent of the production arm selection."""

import math
import unittest
from dataclasses import replace

import numpy as np

from robot.arm import spec
from robot.arm.bank import comparison, idler_check, inertia
from robot.arm.bank.fixed import Fixed

ARM = spec.load()
TRIAL = Fixed(ARM)


class FixedBankTest(unittest.TestCase):
    def test_independent_installed_bank(self):
        original = ARM.bank_model
        a, b = map(inertia.estimate, (original, TRIAL))
        self.assertAlmostEqual(a.mass, 1.04306, places=5)
        self.assertAlmostEqual(b.mass, 0.86158, places=5)
        self.assertEqual(
            (comparison.counts(original), comparison.counts(TRIAL)), (137, 99)
        )
        self.assertLess(b.tensor[0, 0], a.tensor[0, 0])
        self.assertAlmostEqual(b.added(ARM, 90, 90)[1], 0.346, places=3)
        self.assertEqual(original.layout.stroke, 2 * TRIAL.travel)
        self.assertAlmostEqual(TRIAL.reserve, 2)
        self.assertNotEqual(original.layout.spring, TRIAL.spring)
        names = []
        for step in comparison.script(original, TRIAL)["commands"]:
            if step["command"] == "material.assign":
                names.extend(step["params"]["bodies"])
        self.assertEqual(len(names), len(set(names)))
        self.assertEqual(
            len(names), sum(1 for model in (original, TRIAL) for _ in model.instances())
        )
        self.assertEqual(sum(name.startswith("Fixed Plunger") for name in names), 6)
        self.assertIs(ARM.bank_model, original)

    def test_two_leg_force_and_length(self):
        for l in idler_check.channels(TRIAL):
            for t in (0, TRIAL.travel):
                for walk in (-l.walk / 2, 0, l.walk / 2):
                    start, touch, _ = TRIAL.contacts(l, t, walk)
                    span = touch - start
                    for point, axis, r in (
                        (start, [TRIAL.spindle, walk, TRIAL.drum_z], l.radius),
                        (touch, [TRIAL.x, 0, TRIAL.height - t], l.idler),
                    ):
                        self.assertAlmostEqual(np.linalg.norm(point - axis), r)
                        self.assertAlmostEqual((point - axis) @ span, 0)
                    result = idler_check.sample(TRIAL, l, t, walk)
                    self.assertAlmostEqual(
                        result.resultant, math.hypot(result.axial, result.side)
                    )
                    self.assertAlmostEqual(
                        result.ratio * result.tension, 19.61 * (1 + t)
                    )
                    self.assertLess(abs(result.fleet), 2.8)
                    self.assertLess(result.side, 3.7)
                    self.assertLess(result.drag, 2.3)
        # With a vertical run and centred winding the two pulls add exactly.
        row = idler_check.sample(TRIAL, TRIAL.layout, 5, 0)
        self.assertAlmostEqual(row.ratio, 2)
        self.assertAlmostEqual(row.resultant, 120)
        self.assertAlmostEqual(row.side, 0)
        self.assertAlmostEqual(
            idler_check.strength(TRIAL, 120)["axle bending"], 24.45, places=2
        )

    def test_guides_stops_and_clearance(self):
        self.assertGreater(idler_check.envelopes(TRIAL), 2.4)
        length, pack, gaps = idler_check.installation(TRIAL)
        self.assertAlmostEqual(length, 0.5866)
        self.assertAlmostEqual(pack.radius, 0.077)
        self.assertAlmostEqual(pack.length, 0.127)
        self.assertGreater(min(gaps.values()), 2)
        l = TRIAL.layout.channel(0)
        members = {p.name: p.solid for p in TRIAL.station(l, TRIAL.travel, l.walk / 2)}
        idler_check.tracking(TRIAL, l, TRIAL.travel, l.walk / 2, members)
        self.assertAlmostEqual(members["Cross_pin"].min_gap(members["Board"], 5), 2)
        for position in (0, 5, 10):
            solids = {p.name: p.solid for p in TRIAL.station(l, position, 0)}

            def center(name, solids=solids):
                bounds = solids[name].bounding_box()
                return np.mean((bounds[:3], bounds[3:]), axis=0)

            np.testing.assert_allclose(
                center("Magnet") - center("Hall"), [0, -8.3, 5 - position]
            )
            self.assertAlmostEqual(center("Idler")[2], 97 - position)
            self.assertEqual(
                solids["STS3215"].bounding_box(), members["STS3215"].bounding_box()
            )

    def test_invalid_spring_or_key(self):
        for edit in ({"preload": 0.0031}, {"key": 0.008}, {"travel": 0.020}):
            bank = replace(ARM.bank, study=replace(ARM.bank.study, **edit))
            with self.assertRaises(spec.SpecError):
                Fixed(replace(ARM, bank=bank))
