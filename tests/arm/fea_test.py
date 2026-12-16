"""Check the reference problem and fork study without running the optimizer's full sweep."""

import math
import tempfile
import unittest
from pathlib import Path

import ngsolve as ng
import numpy as np
from netgen.occ import X

from robot.arm import catalog, hubs, spec
from robot.arm.fea import fork, geometry, report, search, study, verify
from robot.arm.fea.elastic import Elastic
from robot.arm.sheet import Sheet, dxf


class PlateTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.load()
        cls.stock = cls.arm.arm.sheet

    def test_shoulder_reference(self):
        check = verify.cantilever()
        self.assertAlmostEqual(check["beam_mm"], 0.1395, places=4)
        self.assertAlmostEqual(check["root_MPa"], 12.83, places=2)
        self.assertLess(check["last_change"], 0.02)
        self.assertLess(abs(check["meshes"][-1]["relative_error"]), 0.1)

    def test_uniform_tension(self):
        # Zero Poisson ratio makes a clamped end consistent with the exact field.
        p = Sheet(
            "coupon", "", 0.005, 2700.0, ((0, 0), (0, 0.01), (0.02, 0.01), (0.02, 0))
        )
        solid = geometry.solid(p)
        self.assertAlmostEqual(solid.center.z, 2.5)
        solid.faces.Min(X).name = "root"
        solid.faces.Max(X).name = "end"
        solver = Elastic(geometry.mesh(solid, 4.0), 70000.0, 0.0, "root")
        load = solver.load()
        load += 12 * solver.v[0] * ng.ds("end")
        _, disp = solver.solve(load)
        metrics, stress = solver.stress()
        field = solver.field(disp, stress, p.mass * 1000)
        self.assertAlmostEqual(metrics["vm_p95_MPa"], 12.0)
        np.testing.assert_allclose(field.stress, 12.0)
        np.testing.assert_allclose(
            disp[:, 0], 12 * field.points[:, 0] / 70000.0, atol=1e-10
        )

    def test_torque_and_supports(self):
        plate = next(fork.ears(self.arm, self.stock))
        readings = fork.analyze(self.arm, plate, 9.0, ("bolts",))
        self.assertLess(readings["volume_error"], 0.015)
        cases = readings["fixtures"]["bolts"]
        for case in fork.cases(self.arm, plate.thickness):
            row = cases[case.name]
            np.testing.assert_allclose(
                row["load_N"], [0, 0, 50 if case.name == "side" else 0], atol=1e-6
            )
            self.assertAlmostEqual(
                row["moment_Nmm"][2], case.torque_Nm * 1000, places=4
            )
            np.testing.assert_allclose(
                row["reaction_moment_Nmm"], -np.array(row["moment_Nmm"]), atol=1e-4
            )
            self.assertGreater(row["vm_p95_MPa"], 0)
            self.assertGreater(row["vm_peak_MPa"], row["vm_p95_MPa"])
        self.assertAlmostEqual(
            cases["rated"]["work_Nmm"] / cases["mid"]["work_Nmm"], (7.5 / 22) ** 2
        )

    def test_mirrored_alignment(self):
        # Line between displaced centres has a slope of .001 along x.
        a = [0.06, 0, 0.04, 0, 0.002, 0]
        b = [-0.06, 0, 0.04, 0, -0.002, 0]
        result = fork.alignment(a, b, 0.5, 60.0)
        self.assertAlmostEqual(result["skew_mrad"], 0)
        self.assertAlmostEqual(result["offset_mm"], 0.06)
        self.assertAlmostEqual(result["span_change_mm"], 0.04)
        self.assertAlmostEqual(
            fork.alignment(a, a, 0.5, 60.0, True)["span_change_mm"], 0
        )

    def test_search_webs_and_exports(self):
        domain = search.Domain(self.arm)
        candidates = domain.candidates(5)
        self.assertEqual(len(candidates), 5)
        for cuts in candidates:
            values = np.array(
                [[h.at[0] * 1000, h.at[1] * 1000, h.diameter * 500] for h in cuts]
            )
            self.assertGreaterEqual(min(domain.margins(values.ravel())), 0)
            self.assertGreaterEqual(min(values[:, 2]), domain.minimum)
        cuts = candidates[0]
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            report.export_trials(self.arm, out, {"sample": cuts})
            for plate, trial, solved in zip(
                study.blanks(self.arm, ()),
                study.blanks(self.arm, cuts),
                fork.ears(self.arm, self.stock, cuts),
                strict=True,
            ):
                text = (out / "trials" / "sample" / f"{plate.name}.dxf").read_text()
                self.assertEqual(text, dxf(trial))
                self.assertLess(trial.holes[0].diameter, solved.holes[0].diameter)
                self.assertEqual(trial.holes[:7], plate.holes)
                self.assertAlmostEqual(
                    search.length_mm(trial) - search.length_mm(plate),
                    sum(math.pi * h.diameter * 1000 for h in cuts),
                )
                self.assertAlmostEqual(
                    geometry.solid(solved).mass,
                    solved.area * solved.thickness * 1e9,
                    places=4,
                )

    def test_thin_stock_breaks_stack(self):
        base = study.stack(self.arm, hubs.layout(self.arm).t * 1000)
        self.assertEqual(base["protrusion_mm"], 0)
        self.assertGreater(base["engagement_mm"], base["required_mm"])
        for stock in self.arm.fork_study.gauges:
            trial = study.stack(self.arm, catalog.load().sheets[stock].thickness * 1000)
            self.assertGreater(trial["protrusion_mm"], 0)
            self.assertGreater(trial["bearing_overhang_mm"], 0)
