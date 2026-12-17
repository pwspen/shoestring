"""Checks on both sides of the useful cone and all five shaft readers."""

import unittest
from dataclasses import replace

import numpy as np

from robot.arm import bowden, hand, spec, tripod, wrist_cad, wrist_study


class WristTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.load()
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
        self.assertEqual(self.screen.gaps(*wrist_study.pose(60, 90))["rigid_mm"], 0)

    def test_housings_hold_length_as_the_hand_moves(self):
        for az in range(0, 360, 45):
            p, d = wrist_study.pose(self.t.tilt, az)
            paths, radii = bowden.routes(self.t, p, d, samples=201)
            chords = np.linalg.norm(np.diff(paths, axis=1), axis=2)
            np.testing.assert_allclose(chords.sum(axis=1), self.t.housing, atol=5e-6)
            end = self.t.plate + self.t.socket / 2
            rot = bowden.rotation(p, d)
            np.testing.assert_allclose(paths[:, 0, 0], -self.t.guide - end)
            np.testing.assert_allclose((paths[:, -1] @ rot)[:, 0], self.t.anchor + end)
            self.assertGreaterEqual(min(radii), self.t.bend)
            self.assertGreater(
                min(bowden.closing_force(self.t, radii)), self.t.return_force
            )
        with self.assertRaises(spec.SpecError):
            bowden.routes(replace(self.t, housing=self.t.anchor), 0, 0)

    def test_reader_on_opposite_side_of_each_joint(self):
        bodies = self.screen.bodies

        def find(link, name):
            return next(s for s in bodies[link] if s.name == name)

        x = self.arm.links["forearm"].length
        locations = [
            ("wrist_pitch", "carrier", "forearm", (x, 0, 0), 1),
            ("wrist_yaw", "carrier", "hand", (0, 0, 0), 2),
        ]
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
        self.assertLess(self.t.shaft_bore, self.t.magnet[0])

    def test_pivot_tradeoff_and_plate_budget(self):
        split, paired, common = list(wrist_study.comparison(self.screen))
        self.assertLess(split[1], paired[1])
        self.assertAlmostEqual(split[2], paired[2])
        self.assertLess(common[1], split[1])
        self.assertLess(common[2], split[2])
        mass, lift, fold = wrist_study.properties(self.screen, True)
        self.assertLess(mass, 120)
        self.assertLess(lift, 0.14)
        self.assertLess(fold, 0.04)

    def test_inspection_has_three_housings_and_five_encoders(self):
        steps = wrist_cad.script(self.screen)["commands"]
        pipes = [
            s["params"]["body_name"] for s in steps if s["command"] == "solid.pipe"
        ]
        self.assertEqual(pipes, [name + " housing" for name in hand.DIGITS])
        self.assertEqual(
            sum(s["params"].get("body_name", "").endswith("_encoder") for s in steps), 5
        )
