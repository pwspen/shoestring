"""Checks on both sides of the useful cone and the three finger readers."""

import unittest
from dataclasses import replace
from itertools import combinations
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from manifold3d import Manifold
from scipy.optimize import brentq

from robot.arm import (
    bowden,
    hand,
    routing,
    spec,
    tripod,
    wrist_cad,
    wrist_inertia,
    wrist_study,
)


class WristTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.load(wide=False)
        cls.t = cls.arm.tripod
        cls.screen = wrist_study.Screen(cls.arm)

    def test_loaded_combined_tilt(self):
        for az in range(0, 360, 30):
            p, d = wrist_study.pose(self.t.tilt, az)
            row = wrist_study.workload(self.arm, p, d) | self.screen.gaps(p, d)
            wrist_study.verify(self.t, row)
            for torque in [(self.t.test_torque, 0), (0, -self.t.test_torque)]:
                tripod.pulls(self.arm, p, d, [0] * 3, torque)
        with self.assertRaisesRegex(spec.SpecError, "outside"):
            tripod.pulls(self.arm, *np.radians([self.t.tilt] * 2), [0] * 3)
        self.assertLess(
            self.screen.gaps(*wrist_study.pose(60, 90))["wrist_margin_deg"], 0
        )

    def test_housings_hold_length_as_the_hand_moves(self):
        for az in range(0, 360, 45):
            p, d = wrist_study.pose(self.t.tilt, az)
            paths, radii = bowden.routes(self.arm, p, d, samples=801)
            chords = np.linalg.norm(np.diff(paths, axis=1), axis=2)
            np.testing.assert_allclose(chords.sum(axis=1), self.t.housing, atol=5e-6)
            rot = bowden.rotation(p, d)
            np.testing.assert_allclose(
                paths[:, 0, 0], -self.t.guide - self.t.fan + self.t.flange
            )
            np.testing.assert_allclose(
                paths[:, -1] @ rot, bowden.seats(self.arm), atol=1e-10
            )
            loop = bowden.loop(self.arm, p, d)
            np.testing.assert_allclose(
                loop.outlet @ rot, bowden.tangents(self.arm)[2], atol=1e-10
            )
            np.testing.assert_allclose(loop.arcs[0].tangent, np.tile([1, 0, 0], (3, 1)))
            for u, v in zip(loop.arcs[::2], loop.arcs[1::2], strict=True):

                def terminal(arc):
                    return (
                        np.cos(arc.turn) * arc.tangent + np.sin(arc.turn) * arc.normal
                    )

                np.testing.assert_allclose(terminal(u), -terminal(v), atol=1e-9)
            self.assertGreaterEqual(min(radii), self.t.bend)
            self.assertGreater(
                min(routing.closing(self.arm, routing.angles(self.arm, p, d))),
                self.t.return_force,
            )
        with self.assertRaises(spec.SpecError):
            bowden.routes(
                replace(self.arm, tripod=replace(self.t, housing=self.t.anchor)), 0, 0
            )

    def test_reader_on_opposite_side_of_each_joint(self):
        bodies = self.screen.bodies

        def find(link, name):
            return next(s for s in bodies[link] if s.name == name)

        for link in ("forearm", "hand"):
            self.assertAlmostEqual(
                find(link, "wrist_reader_reserve").mass, self.t.reader_mass
            )
        locations = []
        locations.extend((k, k, "hand", j.at, 2) for k, j in self.screen.digits.items())
        for name, rotor, mount, origin, axis in locations:
            magnet = find(rotor, name + "_magnet")
            board = find(mount, name + "_encoder")
            seat = find(mount, name + "_seat")
            offset = np.array(board.at) - magnet.at - origin
            np.testing.assert_allclose(np.delete(offset, axis), 0, atol=1e-10)
            self.assertAlmostEqual(
                abs(offset[axis]), self.t.gap + (self.t.magnet[1] + self.t.board[2]) / 2
            )
            self.assertGreater(seat.size[1], magnet.size[0])
        self.assertLess(self.t.shaft, self.t.magnet[0])

    def test_pinch_small_round_parts(self):
        # Cylinders upright at mid-pad. A short one must miss the lower
        # finger, while a longer one should touch all three at the same curl.
        arm = self.arm
        station = arm.claw_tip[0] / 2
        offset = arm.claw.offset
        for diameter in (0.004, 0.010, 0.020):
            r = diameter / 2
            angle = brentq(
                lambda a, r=r: station * np.sin(a) - offset * (1 - np.cos(a)) - r,
                0,
                np.radians(self.t.finger_range[1]),
            )
            for height in (0.010, 0.060):
                rod = Manifold.cylinder(height, r, quality=192, center=True).translate(
                    (arm.tripod.rotor_station + station, 0, 0)
                )
                for k in hand.DIGITS:
                    finger = self.screen.finger(k, np.degrees(angle))
                    gap = finger.min_gap(rod, 0.01)
                    if height == 0.010 and k == "middle":
                        self.assertGreater(gap, self.t.clearance)
                    else:
                        self.assertLess(gap, 2e-6)
                        self.assertLess((finger ^ rod).volume(), 1e-12)

    def test_assembled_fit_and_cut_set(self):
        s = self.screen
        for group in (s.fork, s.palm | s.cross | {k: s.finger(k, 0) for k in s.digits}):
            for (a, m), (b, n) in combinations(group.items(), 2):
                self.assertLess((m ^ n).volume(), 1e-12, (a, b))
        with TemporaryDirectory() as path:
            wrist_study.profiles(s, Path(path))
            self.assertEqual(
                {p.stem for p in Path(path).glob("*.dxf")},
                {
                    "thrust_disk",
                    "end_cap",
                    "idler_cheek",
                    "finger_rib",
                    "shoe",
                    "lower",
                    "anchor",
                    "ferrule_seat",
                },
            )

    def test_inertia_budget(self):
        bare = wrist_study.Screen(self.arm, attached=False)
        for name, pose in wrist_inertia.POSES.items():
            actual = wrist_inertia.measure(self.screen, pose)
            relative = actual / wrist_inertia.REFERENCE[name]
            self.assertTrue(np.all(wrist_inertia.measure(bare, pose) < actual))
            # Same tool, whole rolling tube through tips, relative to 4254133.
            np.testing.assert_array_less(relative, [1.04, 1.04, 1.10, 1.02, 1.02])

    def test_fan_and_tangents(self):
        self.assertGreater(self.screen.fixed_gap(), 1000 * self.t.clearance)
        for i, (y, z) in enumerate(routing.outlets(self.arm)):
            a = np.arctan2(y, z)
            station = tripod.CHANNELS.index(
                (*tripod.CHANNELS[::2], "thumb", "pair", "splay")[i]
            )
            self.assertAlmostEqual(np.cos(a - station * np.pi / 3), 1)
            self.assertAlmostEqual(np.hypot(y, z), self.arm.bank.exit_radius)
        for name, (guide, end) in zip(
            hand.DIGITS, routing.tails(self.arm), strict=True
        ):
            centre = self.screen.digits[name].at
            radius = end - centre
            self.assertAlmostEqual(np.linalg.norm(radius), self.t.finger_radius)
            self.assertAlmostEqual(radius @ (guide - end), 0)
            self.assertLess(
                np.cross(radius, guide - end) @ self.screen.digits[name].axis, 0
            )
        self.assertFalse(
            any(k.startswith(("redirect", "saddle")) for k in self.screen.palm)
        )
        for i, (start, end) in enumerate(routing.tails(self.arm)):
            np.testing.assert_allclose(
                routing.unit(end - start),
                bowden.loop(self.arm, 0, 0).outlet[i],
                atol=1e-10,
            )

    def test_inspection_has_three_housings_and_three_encoders(self):
        script = wrist_cad.script(self.screen)
        steps = script["commands"]
        self.assertFalse(any(s["command"] == "material.create" for s in steps))
        self.assertEqual(
            sum(
                len(s["params"]["bodies"])
                for s in steps
                if s["command"] == "appearance.assign"
            ),
            script["expect"]["bodies"],
        )
        pipes = [
            s["params"]["body_name"] for s in steps if s["command"] == "solid.pipe"
        ]
        self.assertEqual(
            pipes,
            [f"{name} housing {j}" for j in range(1, 5) for name in hand.DIGITS]
            + list(tripod.CHANNELS[::2]),
        )
        self.assertEqual(
            sum(s["params"].get("body_name", "").endswith("_encoder") for s in steps), 3
        )
