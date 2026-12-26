"""Shell, core and build-axis checks for the printed-part study."""

from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

import numpy as np
from manifold3d import Manifold

from robot.arm.fea.brick import CORNERS, Grid, element
from robot.arm.fea.printing import Layers, Print
from robot.arm.fea.volume import Study, project


class PrintingTest(TestCase):
    profile = Print(2, 0.5, 3, 0.25, 0.4, 1.27, 0.7, 0.65, 1.5)

    def test_shell_skin_and_mass(self):
        part = Manifold.cube((10, 10, 10))
        p = self.profile
        layers = Layers(part, p)
        # Two 1 mm perimeters and two 0.75 mm skins.
        fraction = 8 * 8 * 8.5 / 1000
        self.assertAlmostEqual(layers.estimate(p)["core"], fraction)
        self.assertAlmostEqual(layers.estimate(p)["grams"], 1.27 * (1 - 0.6 * fraction))
        solid = replace(p, infill=1)
        self.assertAlmostEqual(layers.estimate(solid)["grams"], 1.27)
        g = Grid(part, 1, 1600, 0.38, p)
        k = layers.stiffness(g, p)
        self.assertAlmostEqual(k.min(), 0.4**1.5)
        self.assertGreater(k.max(), k.min())
        np.testing.assert_equal(layers.stiffness(g, solid), np.ones_like(k))
        self.assertTrue(np.all(layers.stiffness(g, replace(p, walls=4)) >= k))
        with self.assertRaises(ValueError):
            layers.core(replace(p, height=0.2))

    def test_infill_budget(self):
        from robot.arm.trio.budget import fit_infill

        p = self.profile
        layers = Layers(Manifold.cube((60, 60, 60)), p)
        selected = fit_infill(layers, p, 200, 0.1)
        mass = layers.estimate(selected)["grams"]
        self.assertLessEqual(mass, 200)
        self.assertEqual(fit_infill(layers, p, mass, 0.1), selected)
        higher = replace(selected, infill=selected.infill + 0.01)
        self.assertGreater(layers.estimate(higher)["grams"], 200)
        self.assertIsNone(fit_infill(layers, replace(p, walls=60), 200, 0.1))

    def test_rotor_budget_fallback(self):
        from unittest.mock import Mock, patch

        from robot.arm.trio import budget, rotor

        part = Manifold.cube((60, 60, 60))
        layers = Layers(part, self.profile)
        study = Mock(material=self.profile)
        grid = study.mesh.return_value
        # The first wall count wins on work but fails on the second mesh.
        with (
            patch.object(layers, "stiffness", side_effect=lambda _, p: p.walls),
            patch.object(rotor, "qualify", side_effect=["peak", ""]),
        ):
            grid.assess.side_effect = lambda _, walls: {"drive": {"work": walls}}
            reference = {"meshes": {"2": {"drive": {"work": 1}}}}
            row = {"print": {"isolated_core": 0, "trapped": 0, "inaccessible": 0}}
            budget.fit_print(study, part, row, layers, (3, 2), reference)
        self.assertEqual(row["profile"]["walls"], 5)
        self.assertEqual(row["meshes"]["3"], row["meshes"]["2"])
        self.assertEqual(row["trials"][0]["reject"], "peak")
        self.assertLessEqual(row["grams"], 200)

    def test_bore_is_perimeter(self):
        cube = Manifold.cube((10, 10, 10))
        bore = Manifold.cube((2, 2, 12)).translate((4, 4, -1))
        core = Layers(cube - bore, self.profile).core(self.profile)
        self.assertFalse(core[6:14, 9, :].any())
        self.assertTrue(core[5, 9, 20])

    def test_build_direction(self):
        p = self.profile
        _, b = element(1, 1600, 0.38, p)
        strain = 0.001
        uniaxial = CORNERS * [
            -0.38 * p.z_ratio * strain,
            -0.38 * p.z_ratio * strain,
            strain,
        ]
        np.testing.assert_allclose(
            b @ uniaxial.ravel(), [0, 0, 1.6 * p.z_ratio, 0, 0, 0], atol=1e-12
        )
        shear = np.zeros_like(uniaxial)
        shear[:, 0] = CORNERS[:, 2] * strain
        self.assertAlmostEqual((b @ shear.ravel())[5], 1.6 * p.shear_ratio / 2.76)

    def test_projection(self):
        y = np.linspace(0, 1, 101)
        sharp, slope = project(y, 18)
        np.testing.assert_allclose(sharp[[0, 50, 100]], [0, 0.5, 1])
        np.testing.assert_allclose(sharp, 1 - sharp[::-1], atol=1e-12)
        self.assertLess(np.mean((sharp > 0.1) & (sharp < 0.9)), 0.15)
        diff = (project(y + 1e-6, 18)[0] - project(y - 1e-6, 18)[0]) / 2e-6
        np.testing.assert_allclose(diff, slope, atol=1e-8)

    def test_printed_cantilever(self):
        def boundary(g):
            f = g.load()
            g.apply(f, [19, 0, 0], [0, 0, -10], 4)
            return g.xyz[:, 0:1] < 0, {"down": f, "up": -f}

        block = Manifold.cube((22, 14, 14)).translate((-1, -7, -7))
        pad = Manifold.cube((4, 14, 14)).translate((-1, -7, -7))
        study = Study(
            pad,
            block,
            boundary,
            1600,
            0.38,
            (0.8, 0.7),
            pitch=2,
            radius=4,
            steps=6,
            material=self.profile,
            sharpening=(2, 4, 6, 8, 10, 14),
            trials=((2, 0.4), (2, 1)),
            reversals=(("down", "up"),),
        )
        with TemporaryDirectory() as root:
            folder = Path(root)
            study.optimize(folder)
            _, a = study.compare(folder, block, (2,), lambda *_: "")
        self.assertTrue(all(not row["reject"] for row in a["records"][1:]))
        other = next(row for row in a["records"][1:] if "trials" in row)
        self.assertEqual(len(other["trials"]), 2)
        self.assertLess(other["trials"][0]["grams"], other["trials"][1]["grams"])
        trace = [row for row in a["iterations"] if row["target"] == 0.7]
        self.assertAlmostEqual(trace[-1]["retained"], 0.7)
        self.assertLess(trace[-1]["gray"], trace[5]["gray"])
        sparse, dense = a["trials"]
        self.assertLess(sparse["grams"], dense["grams"])
        self.assertGreater(
            sparse["cases"]["down"]["work"], dense["cases"]["down"]["work"]
        )
        for key in ("z_amplitude", "shear_amplitude"):
            self.assertGreater(sparse["cases"]["down"][key], 0)
