"""Standard forearm guide, load and Hall sensor regressions."""

import math
import unittest
from dataclasses import replace

import numpy as np
from manifold3d import Manifold

from robot.arm import spec
from robot.arm.bank import export, hall, idler_check, sensor_view
from robot.arm.bank.bodies import Body
from robot.arm.bank.fixed import Fixed

ARM = spec.load()
BANK = ARM.bank_model


class FixedBankTest(unittest.TestCase):
    def test_guide_lands_and_relief(self):
        m = BANK
        saddle = next(p for p in m.stations[0] if p.name == "Saddle").solid
        # Sample the tangential flat on both sides of every bearing edge.
        for z, gap in (
            (12, 0.5),
            (16.9, 0.5),
            (17.1, 0.15),
            (20.9, 0.15),
            (21.1, 0.5),
            (43.6, 0.5),
            (43.8, 0.15),
            (47.6, 0.15),
        ):
            hit = saddle.ray_cast((m.x, 0, z), (m.x, 9, z))[0]
            self.assertAlmostEqual(hit.position[1] - 3.9, gap, places=5)
        self.assertAlmostEqual(m.span, 26.7)
        for p in m.stations[0]:
            if p.name in {"Saddle", "Plunger", "Servo_clamp"}:
                self.assertTrue(export.mesh(p.solid).is_volume)
                self.assertEqual(len(p.solid.decompose()), 1)
        self.assertAlmostEqual(m.reserve, 2.5)
        self.assertAlmostEqual(m.clearance_diameter, 0.167)

    def test_key_slides_and_resists_twist(self):
        m = BANK
        tower = next(p for p in m.stations[0] if p.name == "Saddle").solid
        key = m.key(Body("Gauge", ""), m.tip(m.travel), m.height, "key").solid
        self.assertAlmostEqual(key.min_gap(tower, 1), 0.15, delta=0.001)
        turned = key.translate((-m.x, 0, 0)).rotate((0, 0, 5)).translate((m.x, 0, 0))
        self.assertGreater((tower ^ turned).volume(), 0.1)
        # Even under twist, a stop pin must not become the guide.
        pin = next(p.solid for p in m.stations[0] if p.name == "Cross_pin")
        pin = pin.translate((-m.x, 0, 0)).rotate((0, 0, 3)).translate((m.x, 0, 0))
        self.assertGreater(pin.min_gap(tower, 1), 0.1)

    def test_magnet_inserts_from_fork_before_pulley(self):
        m = BANK
        pieces = {p.name: p.solid for p in m.stations[0]}
        disc = pieces["Magnet"]
        bore = Manifold.batch_hull([disc, disc.translate((0, 0, 80))])
        key = pieces["Plunger"]
        self.assertLess((key ^ bore).volume(), 1e-6)
        self.assertGreater((key ^ disc.translate((0, 0, -0.1))).volume(), 1)
        self.assertGreater((pieces["Axle"] ^ bore).volume(), 1)

    def test_two_leg_force_and_length(self):
        for l in idler_check.channels(BANK):
            for t in (0, BANK.travel):
                for walk in (-l.walk / 2, 0, l.walk / 2):
                    start, touch, _ = BANK.contacts(l, t, walk)
                    span = touch - start
                    for point, axis, r in (
                        (start, [BANK.spindle, walk, BANK.drum_z], l.radius),
                        (touch, [BANK.x, 0, BANK.height - t], l.idler),
                    ):
                        self.assertAlmostEqual(np.linalg.norm(point - axis), r)
                        self.assertAlmostEqual((point - axis) @ span, 0)
                    result = idler_check.sample(BANK, l, t, walk)
                    self.assertAlmostEqual(
                        result.resultant, math.hypot(result.axial, result.side)
                    )
                    self.assertAlmostEqual(
                        result.ratio * result.tension, 19.61 * (0.5 + t)
                    )
                    self.assertLess(abs(result.fleet), 2.8)
                    self.assertLess(result.side, 3.7)
                    self.assertLess(result.drag, 2.76)
        # With a vertical run and centred winding the two pulls add exactly.
        row = idler_check.sample(BANK, BANK.layout, 5, 0)
        self.assertAlmostEqual(row.ratio, 2)
        self.assertAlmostEqual(row.resultant, 120)
        self.assertAlmostEqual(row.side, 0)
        self.assertAlmostEqual(
            idler_check.strength(BANK, 120)["axle bending"], 24.45, places=2
        )

    def test_guides_stops_and_clearance(self):
        self.assertGreater(idler_check.envelopes(BANK), 2.4)
        length, pack, gaps = idler_check.installation(BANK)
        self.assertAlmostEqual(length, 0.5866)
        self.assertAlmostEqual(pack.radius, 0.081)
        self.assertAlmostEqual(pack.length, 0.127)
        self.assertGreater(min(gaps.values()), 2)
        l = BANK.layout.channel(0)
        members = {p.name: p.solid for p in BANK.station(l, BANK.travel, l.walk / 2)}
        idler_check.tracking(BANK, l, BANK.travel, l.walk / 2, members)
        self.assertNotIn("Board", members)
        for position in (0, 1, 5, 10):
            solids = {p.name: p.solid for p in BANK.station(l, position, 0)}

            def center(name, solids=solids):
                bounds = solids[name].bounding_box()
                return np.mean((bounds[:3], bounds[3:]), axis=0)

            np.testing.assert_allclose(
                center("Magnet") - center("Hall"), [0, -9.95, 1 - position], atol=1e-10
            )
            board = BANK.ring.board.solid
            self.assertGreater(solids["Spring"].min_gap(board, 1), 0.75)
            self.assertGreater(solids["Cross_pin"].min_gap(board, 5), 4.5)
            self.assertGreater(solids["Magnet"].min_gap(solids["Cross_pin"], 4), 2.8)
            self.assertAlmostEqual(center("Idler")[2], 97 - position)
            self.assertEqual(
                solids["STS3215"].bounding_box(), members["STS3215"].bounding_box()
            )

    def test_ring_mount_and_section(self):
        r = BANK.ring
        self.assertEqual(sum(p.name == "Board" for _, p, _ in BANK.instances()), 1)
        self.assertEqual(sum(p.name == "Hall" for _, p, _ in BANK.instances()), 6)
        self.assertEqual(len(r.outline.holes), 13)
        self.assertAlmostEqual(
            r.board.solid.volume(), r.outline.area * r.outline.thickness * 1e9, delta=4
        )
        r.access(BANK)
        self.assertGreaterEqual(r.routing()[2], 0.30)
        original = r.board.solid.volume()
        cut = {p.name: p.solid for p in sensor_view.section(BANK)}
        self.assertLess(cut["Board"].volume(), original)
        self.assertEqual(r.board.solid.volume(), original)
        for name in ("Hall", "Magnet"):
            bounds = cut[name].bounding_box()
            self.assertAlmostEqual((bounds[2] + bounds[5]) / 2, r.die_z)
        self.assertEqual(len(list(sensor_view.underside(BANK))), 7)
        narrow = replace(ARM.bank.guide, board=(0.072, 0.0346))
        trial = Fixed(replace(ARM, bank=replace(ARM.bank, guide=narrow)))
        with self.assertRaisesRegex(spec.SpecError, "tracks"):
            trial.ring.routing()

    def test_low_force_angle_and_field(self):
        old, standard, new = hall.variants(BANK)
        loads = [0, 5, 10, 20, 60, 110]
        _, _, before, _, old_change = hall.sweep(BANK, old, loads)
        _, _, normal, _, _ = hall.sweep(BANK, standard, loads)
        travel, angle, slope, field, change = hall.sweep(BANK, new, loads)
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
        y, z = hall.field(BANK, 0, 10)
        self.assertAlmostEqual(y, 0)
        self.assertAlmostEqual(
            z, 0.5 * (12 / math.hypot(12, 2.5) - 8 / math.hypot(8, 2.5))
        )

    def test_invalid_spring_or_key(self):
        for edit in (
            {"preload": 0.0031},
            {"key": (0.009, 0.009)},
            {"travel": 0.020},
            {"tip": 0.015},
            {"lower": 0.016},
            {"land": 0.007},
            {"corner": 0.004},
            {"relief": 0.0001},
            {"relief": 0.0012},
            {"magnet": (0.006, 0.004)},
        ):
            bank = replace(ARM.bank, guide=replace(ARM.bank.guide, **edit))
            with self.assertRaises(spec.SpecError):
                Fixed(replace(ARM, bank=bank))
