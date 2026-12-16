"""Compare batched workspace maps with isolated poses and drive limits."""

import unittest

import numpy as np

from robot.arm import balance, metrics, parts, rear, spec, workspace


class WorkspaceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        base = spec.load()
        cls.arm = rear.layout(base)
        cls.model = metrics.Assembly(cls.arm)
        cls.grid = workspace.Grid()
        cls.studies = workspace.study(cls.model, base, cls.grid)
        cls.slides = balance.slides(cls.arm)
        cls.limits = np.array(
            [parts.torque_limits(cls.arm, j) for j in cls.arm.joints[:-1]]
        ).T

    def test_inverse_and_guide(self):
        x, z = self.grid.centres()
        for downward in (False, True):
            mask, pose = workspace.samples(self.model, self.grid, downward)
            np.testing.assert_allclose(pose.tip[:, 0], x[mask.valid], atol=1e-12)
            np.testing.assert_allclose(pose.tip[:, 2], z[mask.valid], atol=1e-12)
            self.assertTrue(mask.reachable[mask.valid].all())
            if downward:
                # Vertical line through the pitch axle carries no payload moment.
                np.testing.assert_allclose(
                    pose.hold(1)[:, 4], pose.hold()[:, 4], atol=1e-12
                )
        neutral = self.studies["Neutral"].mask
        # At X 0.31, Z 0.07 the straight wrist conflicts with the hand guide.
        self.assertTrue(neutral.reachable[3, 15])
        self.assertFalse(neutral.valid[3, 15])
        self.assertTrue(self.studies["Downward"].mask.valid[3, 15])
        self.assertFalse(neutral.reachable[15, 20])  # too much lift
        self.assertFalse(neutral.reachable[-1, -1])  # beyond the annulus

    def test_scalar_drive_limits(self):
        # Reconstruct single poses, then apply the reported end loads to each
        # coordinate. Every direction must reach one motor limit without
        # exceeding any others, including at the restrained wrist.
        for name, study in self.studies.items():
            case = study.cases["As drawn"]
            for i in (0, len(study.mass) // 2, len(study.mass) - 1):
                x, z = [q[study.mask.valid][i] for q in self.grid.centres()]
                lift, fold, pitch = self.model.angles(x, z, downward=name == "Downward")
                p = self.model.pose(lift, fold, pitch)
                empty = p.hold() - metrics.assistance(self.slides, lift, fold)
                np.testing.assert_allclose(study.mass[i], p.apparent())
                jac = p.jacobian[:, :3]
                # Motor-coordinate Jacobian for pan, lift and absolute crank.
                drive_jac = jac @ np.array([[1, 0, 0], [0, 1, 0], [0, 1, -1]])
                self.assertAlmostEqual(
                    case.imbalance[i],
                    np.linalg.norm(np.linalg.solve(drive_jac.T, empty[:3])),
                )
                for kg, heat in ((0, case.heat_empty), (1, case.heat_loaded)):
                    effort = p.hold(kg) - metrics.assistance(self.slides, lift, fold)
                    self.assertAlmostEqual(
                        heat[i], max(abs(effort / self.limits[0])) ** 2
                    )
                for budget, limits in zip(
                    (case.rated, case.brief), self.limits, strict=True
                ):
                    payload = p.hold(budget.payload[i]) - metrics.assistance(
                        self.slides, lift, fold
                    )
                    self.assertAlmostEqual(max(abs(payload / limits)), 1)
                    self.assertEqual(
                        budget.limiting[i], np.argmax(abs(payload / limits))
                    )
                    for j, direction in enumerate(np.vstack((np.eye(3), -np.eye(3)))):
                        acceleration = np.linalg.solve(jac, direction)
                        for limit, slope in (
                            (budget.force[i, j], p.jacobian.T @ direction),
                            (
                                budget.acceleration[i, j],
                                p.inertia[:, :3] @ acceleration,
                            ),
                        ):
                            demand = empty + metrics.drives(slope) * limit
                            self.assertAlmostEqual(max(abs(demand / limits)), 1)

    def test_budget_intersection(self):
        # Reverse direction must first cancel the existing +4 N·m. The second
        # drive sees zero slope but cannot exceed its budget even at rest.
        torque = np.array([[4.0, 0.0], [0.0, 7.0]])
        slopes = np.array([[[2.0, 0.0], [-2.0, 0.0]]] * 2)
        maximum, _ = workspace.ceilings(torque, slopes, np.array([6.0, 6.0]))
        np.testing.assert_allclose(maximum[0], [1.0, 5.0])
        self.assertTrue(np.isnan(maximum[1]).all())

    def test_grid_areas_and_brief_envelope(self):
        for study in self.studies.values():
            for case in study.cases.values():
                rated = case.rated
                valid = rated.empty_ok
                self.assertTrue(
                    (case.brief.payload[valid] >= rated.payload[valid]).all()
                )
                self.assertAlmostEqual(
                    rated.area(self.grid, 0), valid.sum() * self.grid.step**2
                )
                self.assertLessEqual(rated.area(self.grid, 1), rated.area(self.grid, 0))
                self.assertLessEqual(
                    rated.area(self.grid, 0), study.mask.valid.sum() * self.grid.step**2
                )
                self.assertTrue(np.isnan(rated.payload[~valid]).all())
            self.assertGreater(
                study.cases["As drawn"].rated.area(self.grid, 1),
                study.cases["No springs"].rated.area(self.grid, 1),
            )
