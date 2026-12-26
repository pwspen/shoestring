"""Geometry regressions for the unpowered PETG bench."""

import math
import unittest

import numpy as np
from manifold3d import Manifold as M

from robot.arm.trio import assembly, check, drive, links, stress, topology, traction
from robot.arm.trio.layout import TRAVEL, TUBE, ZERO, D, P, pin


class TrioTest(unittest.TestCase):
    def test_stiffness_frontier(self):
        from robot.arm.trio.pareto import Sample, frontier, limiting_case

        # Absolute compliance is largest for tip loads, but drive loses
        # more relative stiffness. Never average away that weakness.
        ref = {"drive": {"work": 10}, "tip": {"work": 200}}
        trial = {"drive": {"work": 20}, "tip": {"work": 100}}
        self.assertEqual(limiting_case(ref, trial), (50, "drive"))
        first = Sample(125, 80, "drive", 0.4, 4, 0.4)
        better = first._replace(stiffness=90)
        heavy = first._replace(grams=150, stiffness=90)
        best = first._replace(grams=160, stiffness=105)
        self.assertEqual(list(frontier([best, first, heavy, better])), [better, best])

    def test_a1_mini_fixed_orientation(self):
        self.assertEqual(tuple(P.print_volume), (180, 180, 180))
        part = assembly.orient("turret", M.cube((180, 50, 130)))
        np.testing.assert_allclose(part.extents, (180, 130, 50))
        for axis in range(3):
            size = [4, 4, 4]
            size[axis] = 181
            with self.assertRaisesRegex(ValueError, "drum exceeds A1 mini"):
                assembly.orient("drum", M.cube(tuple(size)))

    def test_slip_selection(self):
        d = drive.select()
        turns = 2 * d.half
        self.assertAlmostEqual(turns, 2.48470, places=5)
        reference = traction.REFERENCE

        def torque(n):
            return traction.limit(d.r, n, reference.preload, reference.friction)

        self.assertAlmostEqual(torque(turns), 15.017, places=3)
        self.assertLess(
            abs(torque(turns) - P.slip_target),
            min(abs(torque(turns + i) - P.slip_target) for i in (-1, 1)),
        )
        self.assertLess(traction.limit(d.r, 100, P.pretension, 0.10), P.slip_target)

    def test_open_fork(self):
        from robot.arm.trio import fork

        body, study = fork.solution()
        self.assertAlmostEqual(P.support_seat - 2 * drive.select().r - P.groove_wall, 8)
        self.assertAlmostEqual(D, 598.2)
        self.assertLess((body - body.mirror((0, 0, 1))).volume(), 1e-4)
        # A plug fits the open throat. The tube clears the bore, then
        # bears on the entire end annulus except across the 2 mm split.
        x = -P.support_seat
        plug = links.along(x - 1, 0, P.fork_throat - 0.05, P.fork_lip + 1)
        self.assertLess((body ^ plug).volume(), 1e-4)
        self.assertLess(
            (body ^ links.along(x - P.socket, 0, TUBE, P.socket)).volume(), 1e-4
        )
        face = links.along(x, 0, TUBE, 1) - links.along(x, 0, TUBE - 0.889, 1)
        self.assertAlmostEqual((face - body).volume(), 2 * 0.889)
        self.assertLess((face.translate((1.1, 0, 0)) - body).volume(), 1e-4)
        self.assertLess(
            study["records"][study["selected"]]["grams"], study["records"][0]["grams"]
        )

    def test_line(self):
        d = drive.select()
        self.assertEqual(d.r, 28.75)
        self.assertAlmostEqual(d.margins()[2], 56.77147, places=5)
        self.assertEqual(P.rim_width, 20)
        for wheel in (1, 2):
            self.assertGreater(d.exit_gap(wheel), 0.035)
        lengths = []
        self.assertAlmostEqual(d.fore_offset - TUBE, 2 * d.r + P.groove_wall)
        for q in np.linspace(-TRAVEL, TRAVEL, 246):
            for side in (-1, 1):
                self.assertAlmostEqual(d.edge(side, 1, q)[1], d.edge(side, 2, q)[1])
            self.assertAlmostEqual(
                d.edge(1, 2, q)[1] - d.edge(-1, 2, q)[1], 6.460, places=3
            )
            path = assembly.route(d, q)
            lengths.append(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
            np.testing.assert_allclose(path[0] + path[-1], [2 * D, 0, 0], atol=1e-9)
            for s, point, entry in [(1, path[0], path[1]), (-1, path[-1], path[-2])]:
                _, z = d.path(s, 2, d.neutral_wrap)
                self.assertAlmostEqual(point[2], entry[2])
                self.assertAlmostEqual(np.dot(entry - [D, 0, 0], point - entry), 0)
                self.assertAlmostEqual(np.linalg.norm(point - entry), 3.5)
                r, a = d.anchor(s).seat
                a += math.tau * q
                np.testing.assert_allclose(
                    point, [D + r * math.cos(a), r * math.sin(a), z]
                )
        self.assertLess(np.ptp(lengths), 0.05)
        rows = check.sweep(d)
        self.assertEqual(len(rows), 246)
        self.assertEqual(rows[0][0], -62)
        self.assertAlmostEqual(rows[-1][0], 182.886, places=2)
        self.assertAlmostEqual(rows[0][3], 0)
        self.assertLess(rows[-1][2], 1e-4)
        self.assertGreaterEqual(np.min(rows[1:-1], axis=0)[2:4].min(), 0.7)
        self.assertAlmostEqual(rows[0][4], 2)
        self.assertGreater(np.min(rows, axis=0)[5:7].min(), 1.4)
        self.assertGreater(np.min(rows, axis=0)[7:].min(), 3)
        self.assertAlmostEqual(P.base_depth, 16)
        self.assertGreater(rows[-1][1], 1.4)

    def test_crossing_strand_clears_raised_shoulder(self):
        d = drive.select()
        # Exclude the normal running rim and intentional groove contact.
        rim = pin(
            0, 0, P.rim_low - 1, 2 * d.r + P.groove_wall, P.rim_width + 2, quality=360
        )
        for side in (-1, 1):
            stop = d.anchor(side)
            shoulder = (stop.land() - stop.tool()) - rim
            for fold in range(-62, 184):
                raised = shoulder.rotate((0, 0, fold - ZERO)).translate((D, 0, 0))
                line = check.strand(d, (fold - ZERO) / 360, -side)
                self.assertGreater(raised.min_gap(line, 10), 2.4, (side, fold))

    def test_flared_socket(self):
        d = drive.select()
        for h in (4, 2):
            old, new = [stress.socket_cheek(d, wide, h) for wide in (False, True)]
            for case in (old, new):
                self.assertAlmostEqual(case["load_N"][2], P.gravity)
            self.assertLess(new["area"], old["area"])
            self.assertLess(new["max_vertex_mm"], old["max_vertex_mm"])
            self.assertLess(new["vm_p95_MPa"], old["vm_p95_MPa"])

    def test_knot_load(self):
        d = drive.select()
        for h in (1.5, 0.9):
            plain, rib = [stress.seat(d, thick, h) for thick in (False, True)]
            for case in (plain, rib):
                self.assertAlmostEqual(
                    case["load_N"][2], P.pretension + P.torque / (4 * d.r)
                )
            self.assertLess(rib["vm_p95_MPa"], plain["vm_p95_MPa"])
            self.assertLess(rib["max_vertex_mm"], plain["max_vertex_mm"])

    def test_print_pack(self):
        d = drive.select()
        parts = assembly.prints(d)
        analysis = topology.optimize(d)
        self.assertTrue(analysis["selected"])
        self.assertGreater(analysis["editable"], 1000)
        self.assertGreaterEqual(analysis["land_gap"], 2)
        self.assertAlmostEqual(analysis["trace"][-1]["retained"], P.web_fraction)
        self.assertEqual(len(analysis["results"]), 2)
        for result in analysis["results"]:
            self.assertLessEqual(result["peak_ratio"], P.web_peak_ratio)
            self.assertEqual(len(result["relieved"]), 10)
        self.assertGreater(d.drum().volume() - parts["drum"].volume(), 3500)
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
        for angle in (-62, 0, 90, 180, 182.74):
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
                    delta[1] * 1000, P.offset + d.fore_offset, places=4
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
