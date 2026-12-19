"""Independently check the new link tree, hand fit and six-channel mapping."""

import math
import unittest
from dataclasses import replace
from itertools import product

import numpy as np

from robot.arm import cad, mesh, spec, tripod

ARM = spec.load()


class TripodTest(unittest.TestCase):
    def test_wrist_jacobian_and_tension(self):
        tilt = math.radians(ARM.tripod.tilt)
        for pitch, side in product(np.linspace(-tilt, tilt, 7), repeat=2):
            pitch, side = tripod.project(ARM.tripod, pitch, side)
            _, jac = tripod.wrist(ARM, pitch, side)
            eps = 1e-6
            numerical = np.column_stack(
                [
                    (
                        tripod.wrist(ARM, pitch + p, side + s)[0]
                        - tripod.wrist(ARM, pitch - p, side - s)[0]
                    )
                    / (2 * eps)
                    for p, s in ((eps, 0), (0, eps))
                ]
            )
            np.testing.assert_allclose(jac, numerical, atol=1e-9)
            for torque in ((0.0, 0.0), (0.1, -0.1)):
                line, tension = tripod.pulls(ARM, pitch, side, [0] * 3, torque)
                self.assertLess(max(abs(line)), ARM.bank.pull / 2)
                np.testing.assert_allclose(-jac.T @ tension, torque, atol=1e-9)
                low, high = tripod.limits(ARM)
                self.assertTrue(np.all((tension > low) & (tension < high[::2])))
        with self.assertRaisesRegex(spec.SpecError, "torque"):
            tripod.pulls(ARM, 0, 0, [0] * 3, (10, 0))

    def test_moving_idler_sensing_range(self):
        # With two loaded legs the lower stop corresponds to 4.90 N per line.
        reference = spec.load(wide=False)
        arm = replace(reference, tripod=replace(reference.tripod, pretension=5))
        _, tension = tripod.pulls(arm, 0, 0, [0] * 3)
        np.testing.assert_allclose(tension, 5)
        for load in (4.8, 99):
            variant = replace(arm, tripod=replace(arm.tripod, pretension=load))
            with self.assertRaisesRegex(spec.SpecError, "tension"):
                tripod.pulls(variant, 0, 0, [0] * 3)

    def test_single_curl(self):
        self.assertEqual(ARM.bank.count, 6)
        for i, name in enumerate(tripod.DIGITS):
            openings = [math.radians(50)] * 3
            openings[i] = 0
            line, _ = tripod.pulls(ARM, 0, 0, openings)
            self.assertEqual(
                np.flatnonzero(line > 1e-9).tolist(), [tripod.CHANNELS.index(name)]
            )
            self.assertAlmostEqual(
                max(line), ARM.tripod.finger_radius * math.radians(50)
            )

    def test_tripod_cad(self):
        data = cad.script(ARM, three_finger=True)
        joints = [
            step["params"]
            for step in data["commands"]
            if step["command"] == "joint.as_built"
        ]
        self.assertEqual(
            [j["name"] for j in joints if j["a"] == "hand"], list(tripod.DIGITS)
        )
        self.assertFalse(any(j["name"] == "wrist_roll" for j in joints))
        self.assertFalse(
            any(s["command"] == "joint.motion_link" for s in data["commands"])
        )

    def test_wrist_and_finger_clearance(self):
        b, h = tripod.assembly(ARM)
        x = ARM.links["forearm"].length
        fork = [
            mesh._solid(s).translate((-x, 0, 0))
            for s in b["forearm"]
            if s.name.startswith(("pitch_race", "wrist_", "yoke_", "line_guide"))
            or s.name == "tube"
        ]
        hand = [mesh._solid(s) for s in b["hand"]]
        cross = [mesh._solid(s) for s in b["carrier"]]
        tilt = ARM.tripod.tilt
        for pitch, side in product((-tilt, 0, tilt), repeat=2):
            pitch, side = np.degrees(
                tripod.project(ARM.tripod, *np.radians((pitch, side)))
            )
            for part in hand:
                turned = part.rotate((0, 0, side))
                for fixed in cross:
                    # Faceted pin in a bore with the same nominal diameter.
                    self.assertLess((turned ^ fixed).volume(), 1e-10)
                for fixed in fork:
                    self.assertLess(
                        (turned.rotate((0, -pitch, 0)) ^ fixed).volume(), 1e-12
                    )
        for j in h:
            if j.name not in tripod.DIGITS:
                continue
            for solid in b[j.child]:
                finger = mesh._solid(solid)
                for angle in (0, 15, 30, 50):
                    moving = finger.rotate((0, 0, angle * j.axis[2])).translate(j.at)
                    for fixed in hand:
                        self.assertLess((moving ^ fixed).volume(), 1e-12)
