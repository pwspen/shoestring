"""Trial sliding contacts, torque authority and hand clearance."""

import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from robot.arm import spec, tripod, wide_study, wide_wrist, wrist_cad, wrist_study


class WideWristTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.load()
        cls.screen = wrist_study.Screen(cls.arm)

    def test_route_derivatives_and_contact(self):
        for angles in [(-80, 0), (-64, 6), (0, 0), (30, 15), (80, 0)]:
            p, d = np.radians(angles)
            path = tripod.route(self.arm, p, d)
            numeric = np.column_stack(
                [
                    (
                        tripod.route(self.arm, p + x, d + y).length
                        - tripod.route(self.arm, p - x, d - y).length
                    )
                    / 2e-6
                    for x, y in ((1e-6, 0), (0, 1e-6))
                ]
            )
            np.testing.assert_allclose(path.jac, numeric, atol=1e-8)
            lengths = [
                np.linalg.norm(np.diff(line, axis=0), axis=1).sum()
                for line in path.paths(self.arm.tripod.cord_bend)
            ]
            np.testing.assert_allclose(lengths, path.length, atol=4e-6)
            if abs(angles[0]) == 80:
                direct = wide_wrist.route(self.arm, p, d, bars=False)
                self.assertEqual(len(set(np.sign(direct.jac[:, 0]))), 1)
                self.assertEqual(len(set(np.sign(path.jac[:, 0]))), 2)

    def test_taper_and_loaded_bias(self):
        arm = self.arm
        w = arm.wide_wrist
        t = arm.tripod
        for p, d in wide_wrist.poses(w, 8):
            np.testing.assert_allclose(tripod.project(t, p, d), (p, d), atol=1e-12)
            path = tripod.route(arm, p, d)
            _, available, _ = wide_wrist.capacity(arm, path)
            self.assertGreater(available, t.test_torque)
            torque = (0, -t.test_torque)
            _, loads = tripod.pulls(arm, p, d, [0] * 3, torque)
            np.testing.assert_allclose(-path.jac.T @ loads, torque, atol=1e-10)
        with self.assertRaisesRegex(spec.SpecError, "outside"):
            tripod.pulls(arm, *np.radians([w.pitch, w.side]), [0] * 3)
        self.assertIsNone(spec.load(wide=False).tripod.wide)

    def test_physical_endpoints(self):
        for angles in [(-80, 0), (80, 0), (-60, -12), (0, 30)]:
            row = wide_study.sample(self.screen, *np.radians(angles))
            for key in ["rigid_mm", "cable_mm", "between_mm"]:
                self.assertGreaterEqual(row[key], 1000 * self.arm.tripod.clearance, key)
            if row["edge_mm"] is not None:
                self.assertGreater(row["edge_mm"], 0)
            self.assertGreater(row["yokes_mm"], 0)
            self.assertGreater(row["travel_mm"], 0)
            self.assertGreater(row["lip_deg"], 0)
            self.assertGreaterEqual(row["bend_mm"], 1000 * self.arm.tripod.bend)

    def test_default_profiles_replace_reference_cheeks(self):
        with TemporaryDirectory() as folder:
            path = Path(folder)
            stale = path / "idler_cheek.dxf"
            stale.touch()
            wrist_study.profiles(self.screen, path)
            self.assertFalse(stale.exists())
            self.assertTrue((path / "anchor.dxf").exists())

    def test_default_assembly(self):
        self.assertNotIn("wrist_wheel0", self.screen.fork)
        for i in range(3):
            self.assertGreater(self.screen.fork[f"wrist_bar{i}"].volume(), 0)
        self.assertGreater(wrist_cad.script(self.screen)["expect"]["bodies"], 0)
