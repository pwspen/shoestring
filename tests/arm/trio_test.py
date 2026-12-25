"""Geometry regressions for the unpowered PETG bench."""

import math
import unittest

import numpy as np

from robot.arm.trio import assembly, check, drive
from robot.arm.trio.layout import D, P


class TrioTest(unittest.TestCase):
    def test_line(self):
        d = drive.select()
        self.assertEqual(d.r, 32.5)
        self.assertAlmostEqual(d.margins()[2], 39.6)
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
        self.assertAlmostEqual(rows[-1][1], 6.9)

    def test_print_pack(self):
        d = drive.select()
        parts = assembly.prints(d)
        self.assertEqual(len(parts), 8)
        for name, solid in parts.items():
            with self.subTest(name=name):
                self.assertTrue(assembly.orient(name, solid).is_volume)
        self.assertEqual(check.check_tools(parts), 59)
        for angle in (0, 90, 180):
            scene = assembly.scene(parts, d, angle)
            self.assertTrue(all(g.is_volume for g in scene.geometry.values()))
