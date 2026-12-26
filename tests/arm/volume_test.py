"""Brick patch tests and a second, independent topology recipe."""

from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

import numpy as np
from manifold3d import Manifold as M

from robot.arm.fea.brick import CORNERS, element
from robot.arm.fea.volume import Study
from robot.arm.trio import drive, rotor
from robot.arm.trio.layout import P, pin


class VolumeTest(TestCase):
    def test_rigid_modes_and_tension(self):
        k, b = element(2, 1600, 0.38)
        self.assertEqual(np.linalg.matrix_rank(k), 18)
        disp = (CORNERS * [0.002, -0.00076, -0.00076]).ravel()
        np.testing.assert_allclose(b @ disp, [1.6, 0, 0, 0, 0, 0], atol=1e-10)
        self.assertAlmostEqual(disp @ k @ disp, 1.6 * 0.001 * 8)

    def test_cantilever(self):
        def boundary(g):
            f = g.load()
            g.apply(f, [19, 0, 0], [0, 0, -10], 4)
            np.testing.assert_allclose(f.sum(axis=0), [0, 0, -10])
            return g.xyz[:, 0:1] < 0, {"tip": f}

        block = M.cube((22, 14, 14)).translate((-1, -7, -7))
        pad = M.cube((4, 14, 14)).translate((-1, -7, -7))
        s = Study(
            pad, block, boundary, 1600, 0.38, (0.8, 0.65), pitch=2, radius=4, steps=5
        )
        with TemporaryDirectory() as root:
            folder = Path(root)
            s.optimize(folder)

            def check(part, row, reference):
                self.assertLess((pad - part).volume(), 1e-5)
                self.assertGreater(row["meshes"]["2"]["tip"]["deflection"], 0)
                return ""

            winner, analysis = s.compare(folder, block, (2,), check)
            self.assertLess(winner.volume(), block.volume())
            self.assertEqual(len(analysis["records"]), 3)
            with np.load(folder / "stage-1.npz") as data:
                rho = data["values"]
                self.assertAlmostEqual(rho[data["editable"]].mean(), 0.65)
                self.assertTrue(np.all(rho[~data["editable"]] == 1))
                centers = data["cells"]
                line = rho[(centers[:, 0] == 6) & (centers[:, 1] == 0)]
                self.assertGreater(np.ptp(line), 0.02)

    def test_protected_elbow(self):
        d = drive.select()
        required, allowed = rotor.domain(d)
        full = required + allowed
        from robot.arm.trio import assembly

        wheel = d.wheel()
        self.assertTrue(assembly.groove_coupon("drum", wheel, d).is_volume)
        self.assertTrue(assembly.anchor_coupon(wheel, d).is_volume)
        self.assertGreater(full.volume(), 300000)
        self.assertLess((full ^ pin(0, 0, -15, 7.95, 30)).volume(), 1e-6)
        # No bridge can touch the top or bottom of the running band.
        for z in (10.01, -11.99):
            guard = pin(0, 0, z, 60, 1.98) - pin(0, 0, z - 1, 52, 4)
            self.assertLess((full ^ guard).volume(), 1e-6)
        g = Study(
            required,
            allowed,
            lambda grid: rotor.boundary(d, grid),
            P.young,
            P.poisson,
            P.rotor_targets,
        ).mesh(full, P.rotor_pitch)
        self.assertEqual(len(g.names), 11)
        self.assertTrue(np.all(np.linalg.norm(g.loads, axis=0) > 0))
