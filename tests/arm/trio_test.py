"""Geometry regressions for the unpowered PETG bench."""

import math
import unittest

import numpy as np

from robot.arm.trio import assembly, check, drive, topology, traction
from robot.arm.trio.layout import D, P


class TrioTest(unittest.TestCase):
    def test_slip_selection(self):
        d = drive.select()
        turns = 2 * d.half
        self.assertAlmostEqual(turns, 2.48547, places=5)
        reference = traction.REFERENCE

        def torque(n):
            return traction.limit(d.r, n, reference.preload, reference.friction)

        self.assertAlmostEqual(torque(turns), 15.021, places=3)
        self.assertLess(
            abs(torque(turns) - P.slip_target),
            min(abs(torque(turns + i) - P.slip_target) for i in (-1, 1)),
        )
        self.assertLess(traction.limit(d.r, 100, P.pretension, 0.10), P.slip_target)

    def test_line(self):
        d = drive.select()
        self.assertEqual(d.r, 28.75)
        self.assertAlmostEqual(d.margins()[2], 21.6)
        lengths = []
        for step in range(181):
            q = (step - 90) / 360
            path = assembly.route(d, q)
            lengths.append(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
            for s, point in [(1, path[0]), (-1, path[-1])]:
                a, z = d.path(s, 2, P.neutral_wrap)
                a += math.tau * q
                np.testing.assert_allclose(
                    point, [D + 2 * d.r * math.cos(a), 2 * d.r * math.sin(a), z]
                )
        self.assertLess(np.ptp(lengths), 0.05)
        rows = check.sweep(d)
        self.assertEqual(len(rows), 181)
        self.assertGreaterEqual(np.min(rows, axis=0)[2:4].min(), 2.9)
        self.assertAlmostEqual(rows[0][-1], 2)
        self.assertAlmostEqual(P.base_depth, 16)
        self.assertAlmostEqual(rows[-1][1], 0)

    def test_print_pack(self):
        d = drive.select()
        parts = assembly.prints(d)
        analysis = topology.optimize(d)
        self.assertTrue(analysis["selected"])
        self.assertTrue(
            all(case["worst"] <= P.work_ratio for case in analysis["results"])
        )
        self.assertLess(parts["drum"].volume(), 260000)
        self.assertEqual(len(parts), 8)
        for name, solid in parts.items():
            with self.subTest(name=name):
                self.assertTrue(assembly.orient(name, solid).is_volume)
        self.assertEqual(check.check_tools(parts), 64)
        for angle in (0, 90, 180):
            scene = assembly.scene(parts, d, angle)
            self.assertTrue(all(g.is_volume for g in scene.geometry.values()))
            for name in ("upper", "forearm", "drum", "shaft"):
                self.assertAlmostEqual(scene.geometry[name].bounds[:, 2].mean(), 0)
            if angle == 180:
                delta = (
                    scene.geometry["forearm"].centroid
                    - scene.geometry["upper"].centroid
                )
                self.assertAlmostEqual(
                    delta[1] * 1000, P.offset + P.fore_offset, places=4
                )
