"""Retention, rolling tangency and assembly of the six-line cartridge."""

import math
import unittest
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from manifold3d import Manifold

from robot.arm import bowden, fairlead, routing, spec, tripod, wrist_study


class RouterTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.load()
        cls.t = cls.arm.tripod
        cls.screen = wrist_study.Screen(cls.arm)

    def test_print_samples(self):
        with TemporaryDirectory() as folder:
            wrist_study.print_samples(self.screen, Path(folder))
            self.assertEqual(
                {p.stem for p in Path(folder).glob("*.stl")},
                {"cartridge", "sheave", "fairlead", "cup"},
            )

    def test_plug_is_trapped_by_tube_and_both_ears(self):
        fork = self.screen.fork
        cartridge = fork["wrist_cartridge"]
        self.assertEqual(len(cartridge.decompose()), 1)
        shift = 2 * self.t.running
        for key, dx in (("tube", -shift), ("yoke_yoke+", shift), ("yoke_yoke-", shift)):
            self.assertLess((cartridge ^ fork[key]).volume(), 1e-12, key)
            self.assertGreater(
                (cartridge.translate((dx, 0, 0)) ^ fork[key]).volume(), 1e-10, key
            )

    def test_tilted_bore_needs_shorter_rear_barrel(self):
        bad = replace(self.arm, tripod=replace(self.t, bell_inlet=self.t.bell_depth))
        with self.assertRaisesRegex(spec.SpecError, "rim"):
            list(fairlead.trumpet(bad, 0, tripod.eyes(bad)[0]))

    def test_pulley_contact_and_clocking(self):
        fork = self.screen.fork
        for i, path in enumerate(routing.fan(self.arm)[:3]):
            radial = np.array([0, *tripod.eyes(self.arm)[i]]) / self.t.radius
            pin = fork[f"wrist_axle{i}"]
            bounds = np.array(pin.bounding_box()).reshape(2, 3)
            centre = bounds.mean(axis=0)
            # Only the two tangent straights and exit blend leave the wheel.
            distance = np.linalg.norm(path - centre, axis=1)
            self.assertGreaterEqual(distance.min(), self.t.cord_bend - 1e-7)
            self.assertGreater(
                np.isclose(distance, self.t.cord_bend, atol=1e-7).sum(), 3
            )
            np.testing.assert_allclose(
                (path - centre) @ np.cross([1, 0, 0], radial), 0, atol=1e-8
            )
            feed = self.screen.feed[i]
            wheel = fork[f"wrist_wheel{i}"]
            self.assertLess(feed.min_gap(wheel, self.t.clearance), self.t.running)
            self.assertLess((feed ^ wheel).volume(), 1e-12)
            self.assertGreater(wheel.min_gap(pin, self.t.clearance), self.t.running / 2)
            # A wrongly clocked trumpet cannot pass the D-shaped sheet opening.
            centre = np.array([-self.t.guide, *tripod.eyes(self.arm)[i]])
            exit = fork[f"wrist_exit{i}"]
            wrong = exit.translate(-centre).rotate((180, 0, 0)).translate(centre)
            self.assertGreater((wrong ^ fork["line_guide"]).volume(), 1e-11)

    def test_stopper_loads_through_inner_lobe_and_seats_at_outer_lobe(self):
        palm = self.screen.palm
        t = self.t
        for i, point in enumerate(tripod.eyes(self.arm)):
            cup = palm[f"terminal{i}"]
            knot = palm[f"knot{i}"]
            plate = palm["anchor"]
            self.assertGreater(
                (cup.translate((-t.running, 0, 0)) ^ plate).volume(), 1e-11
            )
            self.assertGreater(
                (knot.translate((-t.running, 0, 0)) ^ cup).volume(), 1e-11
            )
            self.assertGreater(
                (palm[f"keeper{i}"].translate((t.running, 0, 0)) ^ plate).volume(),
                1e-11,
            )
            # The keeper is fitted after passing the cup and sliding bare cord.
            offset = -t.key_offset * np.array(point) / t.radius
            for x in np.linspace(-t.key_load, t.key_load, 9):
                for part in (cup, knot):
                    self.assertLess(
                        (part.translate((x, *offset)) ^ plate).volume(), 1e-12
                    )
            wire = Manifold.cylinder(t.plate, self.arm.tendon.line / 2).rotate(
                (0, 90, 0)
            )
            for f in np.linspace(0, 1, 21):
                self.assertLess(
                    (
                        wire.translate((t.anchor, *(point + f * offset))) ^ plate
                    ).volume(),
                    1e-12,
                )
        bad = replace(self.arm, tripod=replace(t, knot=(t.cup_od, t.knot[1])))
        with self.assertRaisesRegex(spec.SpecError, "stopper"):
            tripod.assembly(bad)

    def test_diagonal_tangency_and_housing_stops(self):
        # Diagonals where one return bend approaches the limit.
        for az in (130, 230):
            p, d = wrist_study.pose(self.t.tilt, az)
            wrist_study.verify(self.t, self.screen.gaps(p, d))
            path = tripod.route(self.arm, p, d)
            for points, length in zip(
                path.paths(self.t.cord_bend), path.length, strict=True
            ):
                self.assertAlmostEqual(
                    np.linalg.norm(np.diff(points, axis=0), axis=1).sum(),
                    length,
                    delta=2e-6,
                )
            loop = bowden.loop(self.arm, p, d)
            np.testing.assert_allclose(loop.start[:, 1:], routing.outlets(self.arm)[3:])
            np.testing.assert_allclose(
                loop.first * loop.launch + loop.second * loop.radius,
                self.t.housing,
                atol=1e-7,
            )
            np.testing.assert_allclose(
                loop.paths()[:, -1] @ bowden.rotation(p, d),
                bowden.seats(self.t),
                atol=1e-8,
            )
            self.assertGreater(routing.idler_turn(self.arm), math.radians(self.t.flare))
