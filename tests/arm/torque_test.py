"""One-sided elbow load and torque sweep regressions."""

import unittest
from unittest.mock import Mock

import numpy as np

from robot.arm.trio import drive, rotor, torque
from robot.arm.trio.layout import L, P


class TorqueTest(unittest.TestCase):
    def test_only_tight_strand_and_balanced_tip(self):
        d = rotor.offset_drive(drive.select())
        # Capture the distributed loads before mapping them onto FE nodes.
        grid = Mock(pitch=3, xyz=np.zeros((1, 3)))
        grid.patch.return_value = np.array([0]), np.ones(1)
        grid.load.side_effect = list
        grid.apply.side_effect = lambda f, p, v, r: f.append(
            (np.asarray(p), np.asarray(v))
        )
        _, loads = rotor.boundary(d, grid, poses=(0,), one_sided_nm=2)
        self.assertEqual(len(loads), 2)
        for sign in (-1, 1):
            groove, eye, inner, outer = loads[f"drive 0 {sign}"]
            self.assertAlmostEqual(np.linalg.norm(eye[1].sum(axis=0)), 2000 / (2 * d.r))
            self.assertAlmostEqual(
                (inner[1] + outer[1])[1], -sign * 2000 / (P.fore_seat + L)
            )
            moment = sum(
                np.cross(p, f)[..., 2].sum() for p, f in (groove, eye, inner, outer)
            )
            self.assertAlmostEqual(moment, 0, delta=0.2)
        with self.assertRaises(ValueError):
            rotor.boundary(d, grid, one_sided_nm=-1)

    def test_sweep_units_and_scaling(self):
        values = dict.fromkeys(
            (
                "deflection",
                "peak",
                "p95",
                "alternating",
                "peel",
                "layer_shear",
                "z_amplitude",
                "shear_amplitude",
            ),
            1,
        )
        cases = {"1Nm drive 0 1": values, "drive 0 1": {"peak": 100}}
        data = {"radius_mm": 57.5, "meshes": {"2.7": cases}}
        rows = list(torque.sweep(data))
        self.assertEqual(
            [r["elbow_Nm"] for r in rows], sorted({r["elbow_Nm"] for r in rows})
        )
        for r in rows:
            self.assertAlmostEqual(r["tight_lbf"] * torque.LBF * 0.0575, r["elbow_Nm"])
            self.assertEqual(r["return_lbf"], 0)
            self.assertAlmostEqual(r["peak"], r["elbow_Nm"])
