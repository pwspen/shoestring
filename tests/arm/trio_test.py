"""Geometry regressions for the unpowered PETG bench."""

import math
import unittest

import numpy as np

from robot.arm.trio import assembly, check, drive, links, topology, traction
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
        self.assertEqual(P.rim_width, 20)
        for wheel in (1, 2):
            self.assertGreater(d.exit_gap(wheel), 0.035)
        lengths = []
        for step in range(181):
            q = (step - 90) / 360
            for side in (-1, 1):
                self.assertAlmostEqual(d.edge(side, 1, q)[1], d.edge(side, 2, q)[1])
            self.assertAlmostEqual(
                d.edge(1, 2, q)[1] - d.edge(-1, 2, q)[1], 6.462, places=3
            )
            path = assembly.route(d, q)
            lengths.append(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
            for s, point in [(1, path[0]), (-1, path[-1])]:
                a, z = d.path(s, 2, P.neutral_wrap)
                # The line continues below pitch into the circumferential socket.
                r, a = d.anchor(s).seat
                self.assertLess(r + 3.5, 2 * d.r)
                a += math.tau * q
                np.testing.assert_allclose(
                    point, [D + r * math.cos(a), r * math.sin(a), z]
                )
        self.assertLess(np.ptp(lengths), 0.05)
        rows = check.sweep(d)
        self.assertEqual(len(rows), 181)
        self.assertGreaterEqual(np.min(rows, axis=0)[2:4].min(), 2.9)
        self.assertAlmostEqual(rows[0][4], 2)
        self.assertGreater(np.min(rows, axis=0)[5:].min(), 3)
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
        self.assertLess(parts["drum"].volume(), 190000)
        self.assertEqual(len(parts), 8)
        self.assertTrue(assembly.anchor_coupon(parts["drum"], d).is_volume)
        for name, solid in parts.items():
            with self.subTest(name=name):
                self.assertTrue(assembly.orient(name, solid).is_volume)
        self.assertEqual(check.check_tools(parts, d), 73)
        lift = check.lift_sweep(d, parts)
        self.assertEqual(
            next(row[0] for row in reversed(lift) if min(row[1:]) == 0), -39
        )
        self.assertAlmostEqual(links.FLUSH, 50)
        self.assertAlmostEqual(links.OVERHANG, 25)
        stock = assembly.scene(parts, d, 90, flush=False)
        np.testing.assert_allclose(
            stock.geometry["shaft"].bounds[:, 2], [-0.05, 0.05], atol=1e-6
        )
        for angle in (0, 90, 180):
            scene = assembly.scene(parts, d, angle)
            self.assertTrue(all(g.is_volume for g in scene.geometry.values()))
            self.assertLess(max(map(abs, check.motor_alignment(scene).values())), 1e-4)
            lift, elbow = (
                scene.geometry[name + " motor"].bounds for name in ("lift", "elbow")
            )
            self.assertAlmostEqual(elbow[0, 2] - lift[1, 2], 0.057)
            self.assertAlmostEqual(
                scene.geometry["upper"].bounds[:, 2].mean(),
                (elbow[0, 2] + lift[1, 2]) / 2,
            )
            np.testing.assert_allclose(
                scene.geometry["shaft"].bounds[:, 2], [-0.025, 0.025], atol=1e-6
            )
            self.assertAlmostEqual(scene.geometry["drum"].bounds[0, 2], -0.0246)
            # Deep flanks must continue past the tangent until the cord
            # clears the land, especially at the two limits of travel.
            for wheel in ("pinion", "drum"):
                overlap = scene.geometry[wheel].intersection(scene.geometry["cord"])
                self.assertTrue(overlap.is_empty, (angle, wheel))
            if angle == 180:
                delta = (
                    scene.geometry["forearm"].centroid
                    - scene.geometry["upper"].centroid
                )
                self.assertAlmostEqual(
                    delta[1] * 1000, P.offset + P.fore_offset, places=4
                )

        for part in (
            "upper",
            "shaft",
            "drum",
            "support",
            "bearing 1",
            "shim -1",
            "cord",
        ):
            with self.subTest(part=part):
                stock.geometry[part].apply_translation((0, 0, 0.001))
                with self.assertRaisesRegex(ValueError, "alignment"):
                    check.motor_alignment(stock)
                stock.geometry[part].apply_translation((0, 0, -0.001))
