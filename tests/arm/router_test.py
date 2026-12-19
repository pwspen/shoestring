"""Retention, rolling tangency and assembly of the six-line cartridge."""

import math
import unittest
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from manifold3d import Manifold

from robot.arm import (
    bowden,
    catalog,
    fairlead,
    idler_support,
    routing,
    spec,
    swivel,
    tripod,
    wrist_study,
)


class RouterTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.load(wide=False)
        cls.t = cls.arm.tripod
        cls.screen = wrist_study.Screen(cls.arm)

    def test_print_samples(self):
        with TemporaryDirectory() as folder:
            wrist_study.print_samples(self.screen, Path(folder))
            self.assertEqual(
                {p.stem for p in Path(folder).glob("*.stl")},
                {
                    "collar",
                    "stop0",
                    "stop1",
                    "stop2",
                },
            )

    def test_metal_cap_stack(self):
        fixed = self.screen.fork
        self.assertFalse(any(k.startswith(("yoke_", "pitch_race")) for k in fixed))
        for key, seat in (
            ("wrist_seat", "tube"),
            ("wrist_cartridge", "wrist_seat"),
            ("wrist_hub", "wrist_cartridge"),
        ):
            m, n = fixed[key], fixed[seat]
            self.assertLess((m ^ n).volume(), 1e-12)
            self.assertGreater(
                (m.translate((-self.t.running, 0, 0)) ^ n).volume(), 1e-10
            )
        collar = fixed["wrist_collar"]
        self.assertEqual(len(collar.decompose()), 1)
        self.assertAlmostEqual(
            collar.min_gap(fixed["tube"], self.t.clearance),
            self.t.running,
            delta=0.000025,
        )

    def test_tilted_bore_needs_wall_stock(self):
        bad = replace(self.arm, tripod=replace(self.t, bell_inlet=self.t.bell_radius))
        with self.assertRaisesRegex(spec.SpecError, "rim"):
            fairlead.bell(bad, tripod.eyes(bad)[0])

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
            self.assertEqual(len(fork[f"wrist_exit{i}"].decompose()), 1)
            np.testing.assert_allclose(path[-1], tripod.route(self.arm, 0, 0).start[i])
            self.assertLess((feed ^ fork[f"wrist_exit{i}"]).volume(), 1e-12)

    def test_cheeks_share_bend_pattern_and_capture_eye(self):
        t = self.t
        blank = idler_support.flat(self.arm)
        self.assertEqual(len(blank.bends), 1)
        self.assertEqual(len(blank.holes), 2)
        self.assertGreater(blank.area, 0)
        fork = self.screen.fork
        for i, point in enumerate(tripod.eyes(self.arm)):
            eye = fork[f"wrist_exit{i}"]
            direction = fairlead.direction(t, point)
            radial = np.array([0, *point]) / t.radius
            pin = fork[f"wrist_axle{i}"]
            for sign in (-1, 1):
                cheek = fork[f"wrist_cheek{i}_{sign}"]
                self.assertEqual(len(cheek.decompose()), 1)
                self.assertLess(
                    abs(cheek.volume() / blank.area / t.pulley_wall - 1), 0.02
                )
                self.assertGreater(
                    (pin.translate(t.running * radial) ^ cheek).volume(), 1e-12
                )
                for v in (
                    direction,
                    -direction,
                    radial,
                    -radial,
                    sign * np.cross([1, 0, 0], radial),
                ):
                    self.assertGreater(
                        (eye.translate(t.clearance * v) ^ cheek).volume(), 1e-12
                    )
        for s in self.screen.bodies["forearm"]:
            if s.name.startswith(("wrist_cheek", "wrist_wheel", "wrist_exit")):
                self.assertFalse(s.printed)
                self.assertIn(s.material, ("aluminium", "alumina", "acetal"))

    def test_bead_seats_and_slot_clears_tilted_cord(self):
        palm = self.screen.palm
        t = self.t
        stock = catalog.load().wrist
        plate = palm["anchor"]
        self.assertGreater(stock.ball_od, t.key_seat)
        for i, point in enumerate(tripod.eyes(self.arm)):
            ball = palm[f"terminal{i}"]
            knot = palm[f"knot{i}"]
            self.assertGreater(
                (ball.translate((-t.running, 0, 0)) ^ plate).volume(), 1e-12
            )
            self.assertGreater(
                (knot.translate((-t.running, 0, 0)) ^ ball).volume(), 1e-12
            )
            wire = Manifold.cylinder(t.plate, self.arm.tendon.line / 2).rotate(
                (0, 90, 0)
            )
            offset = -t.key_offset * np.array(point) / t.radius
            for f in np.linspace(0, 1, 21):
                self.assertLess(
                    (
                        wire.translate((t.anchor, *(point + f * offset))) ^ plate
                    ).volume(),
                    1e-12,
                )
        for az in range(0, 360, 15):
            p, d = wrist_study.pose(t.tilt, az)
            _, moved, _, lines, _ = self.screen.geometry(p, d)
            for i, line in enumerate(lines[:3]):
                self.assertGreater(line.min_gap(moved["anchor"], t.rim), t.clearance)
                self.assertLess(
                    (moved[f"terminal{i}"] ^ moved["anchor"]).volume(), 1e-12
                )
                self.assertLess((moved[f"knot{i}"] ^ moved["anchor"]).volume(), 1e-12)
        bad = replace(self.arm, tripod=replace(t, knot=(stock.ball_bore, t.knot[1])))
        with self.assertRaisesRegex(spec.SpecError, "stopper"):
            tripod.assembly(bad)
        with self.assertRaisesRegex(spec.SpecError, "bridge"):
            fairlead.rise(replace(t, key_seat=stock.ball_od))

    def test_swivel_can_lose_steering_or_torque(self):
        poses = [wrist_study.pose(self.t.tilt, az) for az in range(360)]
        rows = list(swivel.sweep(self.arm, poses, [self.t.radius, 0.056], [0]))
        self.assertEqual(len(rows), 4)
        for rear, radius, _, flip, wrap, disk in rows:
            self.assertEqual(flip, radius == self.t.radius)
            if rear == max(catalog.load().cardan.lengths):
                self.assertLess(disk, self.t.test_torque)
            elif not flip:
                self.assertLess(wrap, 5)
                self.assertAlmostEqual(disk, 0.255, delta=0.002)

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
                loop.length,
                self.t.housing,
                atol=1e-7,
            )
            np.testing.assert_allclose(
                loop.paths()[:, -1] @ bowden.rotation(p, d),
                bowden.seats(self.arm),
                atol=1e-8,
            )
            self.assertGreater(routing.idler_turn(self.arm), math.radians(self.t.flare))
