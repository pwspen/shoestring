"""Brick patch tests and a second, independent topology recipe."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

import numpy as np
from manifold3d import Manifold as M
from scipy import ndimage

from robot.arm.fea.brick import CORNERS, Grid, element
from robot.arm.fea.members import Reconstruction, trim_severed
from robot.arm.fea.volume import Study
from robot.arm.trio import assembly, check, drive, links, rotor
from robot.arm.trio.layout import TUBE, ZERO, D, L, P, pin


class VolumeTest(TestCase):
    def test_rigid_modes_and_tension(self):
        k, b = element(2, 1600, 0.38)
        self.assertEqual(np.linalg.matrix_rank(k), 18)
        disp = (CORNERS * [0.002, -0.00076, -0.00076]).ravel()
        np.testing.assert_allclose(b @ disp, [1.6, 0, 0, 0, 0, 0], atol=1e-10)
        self.assertAlmostEqual(disp @ k @ disp, 1.6 * 0.001 * 8)

    def test_reversal_preserves_stress_sign(self):
        block = M.cube((22, 14, 14)).translate((-1, -7, -7))
        g = Grid(block, 2, 1600, 0.38)
        f = g.load()
        g.apply(f, [19, 0, 0], [0, 0, -10], 4)
        g.setup(g.xyz[:, 0:1] < 0, {"a": f, "b": -f})
        rows = g.assess((("a", "b"),))
        self.assertGreater(rows["a"]["peak"], 0)
        self.assertAlmostEqual(rows["a"]["alternating"], rows["a"]["peak"])

    def test_severed_rib(self):
        # A waist too thin for the opening leaves a stub larger than the
        # ordinary pruning budget. Both blocks share the same fixed base.
        before = np.zeros((62, 26, 26), bool)
        before[2:22, 2:23, 2:23] = True
        before[36:60, 2:23, 2:23] = True
        before[20:38, 12, 12] = True
        before[2:60, 2:7, 2:23] = True
        keep = np.zeros_like(before)
        keep[:, 2:7, :] = True
        opened = ndimage.binary_opening(before, iterations=3)
        self.assertGreater(opened[2:22, 7:, :].sum(), 2160)
        single = opened.copy()
        self.assertEqual(trim_severed(before, single, keep), 1)
        self.assertFalse(single[10, 12, 12])
        self.assertTrue(single[42, 12, 12])
        np.testing.assert_array_equal(single[keep], opened[keep])
        # A second contact makes the smaller fragment a bridge.
        keep[:22, 20:, :] = True
        self.assertEqual(trim_severed(before, opened, keep), 0)
        self.assertTrue(opened[10, 12, 12])

    def test_feedback_solve(self):
        def boundary(g):
            force = g.load()
            g.apply(force, [19, 0, 0], [0, 0, -10], 4)
            return g.xyz[:, 0:1] < 0, {"tip": force}

        block = M.cube((22, 14, 14)).translate((-1, -7, -7))
        pad = M.cube((4, 14, 14)).translate((-1, -7, -7))
        study = Study(
            pad,
            block,
            boundary,
            1600,
            0.38,
            (0.7,),
            pitch=2,
            radius=4,
            steps=6,
            mirror_z=True,
            member_radius=1.2,
            sharpening=(2, 4, 6, 8, 10, 14),
        )
        with TemporaryDirectory() as root:
            folder = Path(root)
            study.optimize(folder)
            with np.load(folder / "stage-0.npz") as data:
                cells, values, editable = (
                    data["cells"],
                    data["values"],
                    data["editable"],
                )

            trace = json.loads((folder / "iterations.json").read_text())
        self.assertLess(trace[6]["feedback"], 1)
        self.assertEqual(trace[-1]["feedback"], 1)
        built, _ = Reconstruction(study, cells, ~editable, study.pitch).occupancy(
            values
        )
        self.assertAlmostEqual(trace[-1]["built"], built[editable].mean())
        # Recompute work on the reconstructed cells independently. A
        # density-only solve would give a different compliance.
        grid = study.mesh(pad + block, study.pitch)

        def ratio(rho):
            scale = np.ones(len(cells))
            scale[editable] = 0.001 + 0.999 * rho[editable] ** 3
            return float(
                grid.solve(scale)[0][0] / grid.solve(np.ones(len(cells)))[0][0]
            )

        self.assertAlmostEqual(trace[-1]["worst"], ratio(built))
        self.assertNotAlmostEqual(trace[-1]["worst"], ratio(values))

    def test_design_void_is_not_a_cutter(self):
        def boundary(g):
            f = g.load()
            g.apply(f, [19, 0, 0], [0, 0, -10], 4)
            return g.xyz[:, 0:1] < 0, {"tip": f}

        block = M.cube((22, 18, 18)).translate((-1, -9, -9))
        pad = M.cube((4, 18, 18)).translate((-1, -9, -9))
        probe = M.sphere(0.9).translate((10, 0, 0))
        study = Study(
            pad,
            block,
            boundary,
            1600,
            0.38,
            (0.95,),
            pitch=2,
            steps=3,
            radius=4,
            refine_surface=True,
            design_void=probe,
        )
        with TemporaryDirectory() as root:
            folder = Path(root)
            study.optimize(folder)
            with np.load(folder / "stage-0.npz") as data:
                self.assertNotIn((5, 0, 0), set(map(tuple, data["cells"])))
            body = study.reconstruct(folder, 0)
        # The reconstruction closes a sub-resolution void. A post-cut
        # would leave an enclosed hole in the middle of this block.
        self.assertLess((probe - body).volume(), 1e-5)

    def test_cantilever(self):
        def boundary(g):
            f = g.load()
            g.apply(f, [19, 0, 0], [0, 0, -10], 4)
            np.testing.assert_allclose(f.sum(axis=0), [0, 0, -10])
            return g.xyz[:, 0:1] < 0, {"tip": f}

        block = M.cube((22, 14, 14)).translate((-1, -7, -7))
        pad = M.cube((4, 14, 14)).translate((-1, -7, -7))
        s = Study(
            pad,
            block,
            boundary,
            1600,
            0.38,
            (0.8, 0.65),
            pitch=2,
            radius=4,
            steps=5,
            mirror_z=True,
        )
        with TemporaryDirectory() as root:
            folder = Path(root)
            s.optimize(folder)

            def check(part, row, reference):
                self.assertLess((pad - part).volume(), 1e-5)
                self.assertGreater(row["meshes"]["2"]["tip"]["deflection"], 0)
                return ""

            winner, analysis = s.compare(folder, block, (2,), check)
            self.assertLess((winner - winner.mirror((0, 0, 1))).volume(), 1e-5)
            self.assertLess(winner.volume(), block.volume())
            self.assertEqual(len(analysis["records"]), 3)
            with np.load(folder / "stage-1.npz") as data:
                rho = data["values"]
                self.assertAlmostEqual(rho[data["editable"]].mean(), 0.65)
                self.assertTrue(np.all(rho[~data["editable"]] == 1))
                centers = data["cells"]
                by_cell = dict(zip(map(tuple, centers), rho, strict=True))
                for (x, y, z), value in by_cell.items():
                    self.assertAlmostEqual(value, by_cell[x, y, -z])
                line = rho[(centers[:, 0] == 6) & (centers[:, 1] == 0)]
                self.assertGreater(np.ptp(line), 0.02)

    def test_inside_eyes(self):
        from robot.arm.trio.layout import TRAVEL

        d = rotor.offset_drive(drive.select())
        self.assertEqual(d.cord, 2.5)
        self.assertGreater(d.lead - 2 * (d.groove + d.flare(1) * P.groove_wall), 0.4)
        self.assertGreater(min(d.exit_gap(k) for k in (1, 2)), 0.12)
        self.assertGreater(min(d.margins()[:2]), 1.4)
        lengths = []
        for q in np.linspace(-TRAVEL, TRAVEL, 246):
            path = assembly.route(d, q)
            lengths.append(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
            np.testing.assert_allclose(path[0] + path[-1], [2 * D, 0, 0], atol=1e-9)
            for side in (-1, 1):
                self.assertAlmostEqual(d.edge(side, 1, q)[1], d.edge(side, 2, q)[1])
        self.assertLess(np.ptp(lengths), 0.05)
        ring = d.wheel(interfaces=True)
        for side in (-1, 1):
            eye = d.anchor(side)
            self.assertLess(eye.seat[0] + 3.5, 2 * d.r - 5)
            self.assertLess((eye.knot() - eye.insertion()).volume(), 1e-5)
            pts, f = eye.loads(40)
            # The redirected load and the knot together must transfer
            # the incoming tangent force and its full pitch moment.
            expected = 40 * side * np.array([-np.sin(eye.start), np.cos(eye.start), 0])
            np.testing.assert_allclose(f.sum(axis=0), expected, atol=1e-8)
            self.assertAlmostEqual(
                np.cross(pts, f).sum(axis=0)[2], side * 40 * 2 * d.r, delta=0.2
            )
            gauge = eye.place(eye.elbow(1.4) + eye.tube(1.4, 1))
            self.assertGreater(gauge.rotate((0, 0, -ZERO)).min_gap(ring, 1), 0.19)

    def test_outlets_follow_web(self):
        from dataclasses import replace

        d = rotor.offset_drive(drive.select())
        ring = rotor.wheel_interfaces(d)
        # Fill the web inward past the old outlets on both sides.
        web = pin(0, 0, -10, 54, 20) - pin(0, 0, -11, 43, 22)
        blank = ring + web
        row = {}
        result = d.fit_outlets(blank, row)
        self.assertGreater(row["outlet_length"], 7)
        fitted = replace(d, outlet_length=row["outlet_length"])
        for side in (-1, 1):
            eye = fitted.anchor(side)
            self.assertLess(
                (eye.insertion().rotate((0, 0, -ZERO)) ^ result).volume(), 1e-5
            )
            self.assertGreater(
                eye.outlet().rotate((0, 0, -ZERO)).min_gap(blank, 1), 0.34
            )
            gauge = eye.place(eye.elbow(1.4) + eye.tube(1.4, 1)).rotate((0, 0, -ZERO))
            self.assertLess((gauge ^ result).volume(), 1e-5)
            # The reflected bore must remain solid where it crosses this web.
            other = gauge.mirror((0, 0, 1)) ^ web
            self.assertGreater(other.volume(), 10)
            self.assertLess((other - result).volume(), 1e-5)
        path = assembly.route(fitted, 0)
        np.testing.assert_allclose(path[0] + path[-1], [2 * D, 0, 0], atol=1e-9)

    def test_reeved_cord(self):
        import trimesh

        from robot.arm.trio.layout import TRAVEL

        d = rotor.offset_drive(drive.select())
        drum = d.wheel()
        pinion = d.pinion()
        for q in (-TRAVEL, 0, TRAVEL):
            rope = assembly.cord_mesh(assembly.route(d, q), d.cord)
            self.assertTrue(rope.is_volume)
            for wheel in (
                drum.rotate((0, 0, ZERO + 360 * q)).translate((D, 0, 0)),
                pinion.rotate((0, 0, 720 * q)),
            ):
                overlap = trimesh.boolean.intersection([rope, assembly.mesh(wheel)])
                self.assertTrue(overlap.is_empty)

    def test_stop_face_depth(self):
        from robot.arm.trio import socket_field

        for contact in socket_field.contacts(rotor.offset_drive(drive.select())):
            backing = socket_field.strip(*contact, inset=check.CONTACT_GAP)
            roundoff = socket_field.strip(*contact, inset=0.00008)
            recessed = socket_field.strip(*contact, inset=0.01)
            self.assertLess((backing - roundoff).volume(), 1e-4)
            self.assertGreater((backing - recessed).volume(), 2)

    def test_protected_elbow(self):
        d = rotor.offset_drive(drive.select())
        from robot.arm.trio.envelope import Sweep

        sweep = Sweep(d, links.support())
        required, allowed = rotor.domain(d, sweep)
        # Two probes in the old exclusion. One clears the entire sweep,
        # the other runs into the fork at extension.
        probe = M.sphere(1, quality=32)
        self.assertLess((probe.translate((18, -24, 14)) - allowed).volume(), 1e-4)
        self.assertLess((probe.translate((0, -31, 14)) ^ allowed).volume(), 1e-4)
        # The old prescribed bridge is now optional on both faces.
        field = rotor.blend_rim(d, sweep, np.full((1, 1, 29), -20.0), (17, -63, -14), 1)
        self.assertLess(field[0, 0, 0], 0)
        self.assertEqual(field[0, 0, 0], field[0, 0, -1])
        self.assertLess(field[0, 0, 14], 0)
        # Across the former R87.8 cutoff and behind the stop plane, the
        # outer faces can now grow while the center stays clear.
        for z in (-13, 13):
            self.assertLess((probe.translate((12, -90, z)) - allowed).volume(), 1e-4)
        self.assertLess((probe.translate((12, -90, 0)) ^ allowed).volume(), 1e-4)
        full = required + allowed

        self.assertLess((full ^ links.split_tool(d)).volume(), 1e-5)
        for side in (-1, 1):
            eye = d.anchor(side)
            # No mirrored pockets or bores are imposed on editable stock.
            self.assertGreater(
                (eye.knot().rotate((0, 0, -ZERO)) ^ allowed).volume(), 100
            )
            backing = (
                d.anchor(side)
                .place(probe.translate((2 * d.r - 9, 0, 0)))
                .rotate((0, 0, -ZERO))
            )
            self.assertLess((required ^ backing).volume(), 1e-5)
            self.assertLess((backing - allowed).volume(), 1e-5)
        wheel = d.wheel()
        self.assertTrue(assembly.groove_coupon("drum", wheel, d).is_volume)
        self.assertTrue(assembly.anchor_coupon(wheel, d).is_volume)
        self.assertGreater(full.volume(), 300000)
        self.assertLess((full ^ pin(0, 0, -15, 7.95, 30)).volume(), 1e-6)
        # Both faces may attach across the outer band but must leave the cord lane open.
        for z in (10.01, -11.99):
            guard = pin(0, 0, z, 59, 1.98) - pin(0, 0, z - 1, 55, 4)
            self.assertGreater((full ^ guard).volume(), 350)
        # Above the stop plane, the two sides used to step from 24 to
        # 26 mm, leaving a sliver across each shoulder.
        for sign in (-1, 1):
            across = M.sphere(0.5).translate((71, -58.44, sign * 24.9))
            self.assertLess((across - allowed).volume(), 1e-5)
        self.assertTrue(assembly.nut_coupon(full, d).is_volume)
        differences = allowed - allowed.mirror((0, 0, 1))
        for station in links.STATIONS:
            offset = (P.fore_seat + station, -d.fore_offset - links.PINCH, 0)
            path = links.nut_tool(links.NUT_FLATS, links.NUT_HEIGHT)
            self.assertLess((path.translate(offset) ^ full).volume(), 1e-4)
            nut = links.nut()
            # The side slot retains the nut axially and keys both flats.
            self.assertGreater(
                (
                    nut.translate((0, 0, P.nut_slot_height)).translate(offset)
                    ^ required
                ).volume(),
                40,
            )
            self.assertGreater(
                (nut.rotate((0, 0, 30)).translate(offset) ^ required).volume(), 1
            )
            self.assertLess(
                (pin(0, 0, -30, 5.5, 21).translate(offset) ^ full).volume(), 1e-4
            )
            differences -= pin(0, 0, 9, 5.71, 30).translate(offset)
            differences -= links.nut_tool().mirror((0, 0, 1)).translate(offset)
        self.assertLess(differences.volume(), 1e-4)
        side = (full - rotor.wheel_interfaces(d)) ^ pin(
            0, 0, -P.rotor_lane + 0.01, 61, 2 * P.rotor_lane - 0.02
        )
        self.assertLess((side - pin(0, 0, -10, 53.6, 20)).volume(), 1e-4)
        self.assertEqual(d.fore_offset, 83.05)
        rows = check.sweep(d, rotor.neck(full))
        self.assertEqual((rows[0][0], rows[-1][0]), (-62, 182.5))
        tube = links.along(P.fore_seat, 0, TUBE, L).translate((0, -d.fore_offset, 0))
        for angle, *_ in rows:
            moving = tube.rotate((0, 0, angle)).translate((D, 0, 0))
            for sign in (-1, 1):
                line = check.strand(d, (angle - ZERO) / 360, sign)
                self.assertGreater(moving.min_gap(line, 10), 5.0)
        g = Study(
            required,
            allowed,
            lambda grid: rotor.boundary(d, grid),
            P.young,
            P.poisson,
            P.rotor_targets,
        ).mesh(full, P.rotor_pitch)
        self.assertEqual(len(g.names), 10)
        self.assertEqual(
            set(g.names), {name for pair in rotor.reversal_pairs() for name in pair}
        )
        self.assertTrue(np.all(np.linalg.norm(g.loads, axis=0) > 0))
