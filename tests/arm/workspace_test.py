"""Compare batched workspace maps with isolated poses and drive limits."""

import unittest
from dataclasses import replace

import numpy as np

from robot.arm import balance, metrics, parts, rear, spec, workspace


class WorkspaceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        base = spec.load()
        cls.arm = rear.layout(base)
        cls.model = metrics.Assembly(cls.arm)
        cls.grid = workspace.Grid()
        cls.studies = workspace.study(cls.model, cls.grid)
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
        self.assertTrue(neutral.reachable[15, 20])
        self.assertFalse(neutral.reachable[16, 20])  # too much lift
        self.assertFalse(neutral.reachable[-1, -1])  # beyond the annulus

    def test_scalar_drive_limits(self):
        # Reconstruct single poses, then apply the reported end loads to each
        # coordinate. Every direction must reach one motor limit without
        # exceeding any others, including at the restrained wrist.
        for name, study in self.studies.items():
            case = study.cases["Fixed"]
            for i in (0, len(study.mass) // 2, len(study.mass) - 1):
                x, z = [q[study.mask.valid][i] for q in self.grid.centres()]
                lift, fold, pitch = self.model.angles(x, z, downward=name == "Downward")
                p = self.model.pose(lift, fold, pitch)
                empty = p.hold() - metrics.assistance(self.slides, lift, fold)
                np.testing.assert_allclose(study.mass[i], p.apparent())
                jac = p.jacobian[:, :3]
                # Motor-coordinate Jacobian for pan, lift and absolute crank.
                drive_jac = jac @ np.array([[1, 0, 0], [0, 1, 0], [0, 0.5, -1]])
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
        maximum, _ = workspace.ceilings(
            torque,
            slopes,
            np.array([6.0, 6.0]),
            workspace.Assist.fixed(np.zeros_like(torque)),
        )
        np.testing.assert_allclose(maximum[0], [1.0, 5.0])
        self.assertTrue(np.isnan(maximum[1]).all())

    def test_active_travel_extrema_and_stall(self):
        for slide in self.slides:
            for angle in np.radians([-90, 0, 50, 86]):
                samples = [
                    slide.pull(angle, h).torque
                    for h in np.linspace(*slide.limits, 1001)
                ]
                np.testing.assert_allclose(
                    workspace.travel(slide, angle),
                    [min(samples), max(samples)],
                    atol=0.0002,
                )
        lift, crank = self.slides
        self.assertLess(
            workspace.travel(lift, np.radians(72))[0],
            min(lift.pull(np.radians(72), h).torque for h in lift.limits),
        )
        self.assertLess(workspace.travel(crank, 1.5)[0], crank.pull(1.5).torque)
        weak = replace(
            crank, drive=replace(crank.drive, torque_curve=((0.0, 0.001), (300.0, 0.0)))
        )
        self.assertEqual(workspace.travel(weak, 0), (weak.pull(0).torque,) * 2)

    def test_directional_bounds_and_zero_slope(self):
        assist = workspace.Assist(np.array([-1.0, 1.0]), np.array([3.0, 5.0]))
        gravity = np.array([2.0, 3.0])
        np.testing.assert_allclose(assist.effort(gravity), 0)
        slopes = np.array([[2.0, 0.0], [-2.0, 0.0], [0.0, 1.0]])
        cap, which = workspace.ceilings(gravity, slopes, np.array([6.0, 2.0]), assist)
        np.testing.assert_allclose(cap, [3.5, 4.5, 4.0])
        np.testing.assert_array_equal(which, [0, 0, 1])

    def test_trim_for_load_but_freeze_before_acceleration(self):
        for name, study in self.studies.items():
            _, p = workspace.samples(self.model, self.grid, name == "Downward")
            active = study.cases["Active"]
            fixed = study.cases["Fixed"]
            valid = fixed.rated.empty_ok
            self.assertTrue(
                (
                    active.rated.payload[valid] >= fixed.rated.payload[valid] - 1e-10
                ).all()
            )
            self.assertTrue((active.heat_loaded <= fixed.heat_loaded + 1e-10).all())
            empty = p.hold()
            frozen = workspace.Assist.fixed(empty - study.active.effort(empty))
            preloaded = workspace.evaluate(p, self.arm, frozen)
            np.testing.assert_allclose(
                preloaded.rated.acceleration, active.rated.acceleration
            )
            self.assertTrue((active.rated.force > preloaded.rated.force + 0.01).any())
            self.assertTrue((active.heat_loaded <= preloaded.heat_loaded + 1e-10).all())
            self.assertTrue((study.active.high[:, 2] == 0).all())
            for budget, limits in zip(
                (active.rated, active.brief), self.limits, strict=True
            ):
                kg = budget.payload[:, None]
                effort = study.active.effort(p.hold(kg))
                np.testing.assert_allclose(np.max(abs(effort) / limits, axis=1), 1)
                np.testing.assert_allclose(
                    budget.force[:, 2], budget.payload * metrics.G
                )

    def test_static_controller_at_extension(self):
        point = self.model.pose(17, 17)
        demand = point.hold(1)
        slides = balance.slides(self.arm)
        ideal = workspace.active(slides, point).effort(demand)
        for i, (s, q) in enumerate(zip(slides, np.radians([17, 0]), strict=True), 1):
            if i == 2:
                self.assertEqual(ideal[i], demand[i])
                continue
            for _ in range(1100):
                s.trim(0.002, q, 0, demand[i] - s.pull(q).torque)
                s.advance(0.002, q)
            self.assertAlmostEqual(
                demand[i] - s.pull(q).torque, ideal[i], delta=s.frame.trim_deadband
            )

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
                study.cases["Fixed"].rated.area(self.grid, 1),
                study.cases["Unassisted"].rated.area(self.grid, 1),
            )
