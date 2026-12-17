"""Fixed-servo installation and sliding-servo comparison regressions."""

import math
import unittest
from dataclasses import replace

import numpy as np

from robot.arm import spec
from robot.arm.bank import comparison, hall, idler_check, inertia, sensor_view
from robot.arm.bank.fixed import Fixed

ARM = spec.load()
ORIGINAL, TRIAL = comparison.models(ARM)


class FixedBankTest(unittest.TestCase):
    def test_fixed_bank_on_standard_arm(self):
        original = ORIGINAL
        a, b = map(inertia.estimate, (original, TRIAL))
        self.assertAlmostEqual(a.mass, 1.04306, places=5)
        self.assertAlmostEqual(b.mass, 0.86333, places=5)
        self.assertEqual(
            (comparison.counts(original), comparison.counts(TRIAL)), (137, 100)
        )
        self.assertLess(b.tensor[0, 0], a.tensor[0, 0])
        self.assertAlmostEqual(b.added(ARM, 90, 90)[1], 0.34675, places=5)
        self.assertEqual(original.layout.stroke, 2 * TRIAL.travel)
        self.assertAlmostEqual(TRIAL.reserve, 2.5)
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
        self.assertIs(ARM.bank_model, TRIAL)
        self.assertIsInstance(TRIAL, Fixed)
        self.assertAlmostEqual(TRIAL.clearance_diameter, 0.159)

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
                        result.ratio * result.tension, 19.61 * (0.5 + t)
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
        self.assertNotIn("Board", members)
        for position in (0, 1, 5, 10):
            solids = {p.name: p.solid for p in TRIAL.station(l, position, 0)}

            def center(name, solids=solids):
                bounds = solids[name].bounding_box()
                return np.mean((bounds[:3], bounds[3:]), axis=0)

            np.testing.assert_allclose(
                center("Magnet") - center("Hall"), [0, -9.95, 1 - position], atol=1e-10
            )
            board = TRIAL.ring.board.solid
            self.assertGreater(solids["Spring"].min_gap(board, 1), 0.75)
            self.assertGreater(solids["Cross_pin"].min_gap(board, 5), 4.5)
            self.assertGreater(solids["Magnet"].min_gap(solids["Cross_pin"], 4), 2.8)
            self.assertAlmostEqual(center("Idler")[2], 97 - position)
            self.assertEqual(
                solids["STS3215"].bounding_box(), members["STS3215"].bounding_box()
            )

    def test_ring_mount_and_section(self):
        r = TRIAL.ring
        self.assertEqual(sum(p.name == "Board" for _, p, _ in TRIAL.instances()), 1)
        self.assertEqual(sum(p.name == "Hall" for _, p, _ in TRIAL.instances()), 6)
        self.assertEqual(len(r.outline.holes), 13)
        self.assertAlmostEqual(
            r.board.solid.volume(), r.outline.area * r.outline.thickness * 1e9, delta=4
        )
        r.access(TRIAL)
        self.assertGreaterEqual(r.routing()[2], 0.30)
        original = r.board.solid.volume()
        cut = {p.name: p.solid for p in sensor_view.section(TRIAL)}
        self.assertLess(cut["Board"].volume(), original)
        self.assertEqual(r.board.solid.volume(), original)
        for name in ("Hall", "Magnet"):
            bounds = cut[name].bounding_box()
            self.assertAlmostEqual((bounds[2] + bounds[5]) / 2, r.die_z)
        self.assertEqual(len(list(sensor_view.underside(TRIAL))), 7)
        narrow = replace(ARM.bank.study, board=(0.072, 0.0346))
        trial = Fixed(replace(ARM, bank=replace(ARM.bank, study=narrow)))
        with self.assertRaisesRegex(spec.SpecError, "tracks"):
            trial.ring.routing()

    def test_low_force_angle_and_field(self):
        old, standard, new = hall.variants(TRIAL)
        loads = [0, 5, 10, 20, 60, 110]
        _, _, before, _, old_change = hall.sweep(TRIAL, old, loads)
        _, _, normal, _, _ = hall.sweep(TRIAL, standard, loads)
        travel, angle, slope, field, change = hall.sweep(TRIAL, new, loads)
        self.assertEqual((before[1], normal[1]), (0, 0))
        self.assertEqual((slope[0], slope[-1]), (0, 0))
        self.assertGreater(slope[1], 1.6)
        self.assertGreater(slope[2], 1.5 * before[2])
        self.assertLess(slope[4], before[4])
        self.assertGreater(change[2], old_change[2])
        self.assertLess(change[3], old_change[3])
        self.assertTrue(np.all(np.diff(angle) > 0))
        self.assertTrue(np.all(field > 0))
        self.assertEqual((travel[0], travel[-1]), (0, 10))
        # Independent on-axis expression for a uniformly magnetized cylinder.
        y, z = hall.field(TRIAL, 0, 10)
        self.assertAlmostEqual(y, 0)
        self.assertAlmostEqual(
            z, 0.5 * (12 / math.hypot(12, 2.5) - 8 / math.hypot(8, 2.5))
        )

    def test_invalid_spring_or_key(self):
        for edit in ({"preload": 0.0031}, {"key": 0.008}, {"travel": 0.020}):
            bank = replace(ARM.bank, study=replace(ARM.bank.study, **edit))
            with self.assertRaises(spec.SpecError):
                Fixed(replace(ARM, bank=bank))
