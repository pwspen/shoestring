"""Load transfer and free design space for the Trio shoulder study."""

import unittest

import numpy as np

from robot.arm.fea.brick import Grid
from robot.arm.trio import drive, frame, links, shoulder
from robot.arm.trio.layout import P


class ShoulderTest(unittest.TestCase):
    def test_print_frame_loads(self):
        for name, solid in (("lift", links.lift()), ("turret", frame.turret())):
            for pitch in P.rotor_meshes if name == "lift" else P.turret_meshes:
                grid = Grid(shoulder.orient(name, solid), pitch, P.young, P.poisson)
                fixed, loads = shoulder.boundary(grid, name)
                self.assertTrue(fixed.any())
                self.assertEqual(len(loads), 2 if name == "lift" else 4)
                for case, load in loads.items():
                    sign = int(case.split()[1])
                    if name == "lift":
                        force = [-2 * P.pretension, P.gravity, 0]
                        origin = [P.seat, P.offset, 0]
                        moment = [0, 0, sign * P.torque]
                    else:
                        force = [2 * P.pretension, 0, -P.gravity]
                        origin = [
                            0,
                            -(
                                P.lift_face
                                if case.startswith("seat0")
                                else P.drive_face
                            ),
                            0,
                        ]
                        moment = [0, sign * P.torque, 0]
                    np.testing.assert_allclose(load.sum(axis=0), force, atol=1e-8)
                    np.testing.assert_allclose(
                        np.cross(grid.xyz - origin, load).sum(axis=0), moment, atol=1e-8
                    )
                    self.assertFalse(load[fixed[:, 0]].any())

    def test_lift_stock(self):
        required, stock = shoulder.lift_domain(drive.select())
        ref = links.lift()
        self.assertLess((required - ref).volume(), 0.001)
        self.assertGreater((stock - ref).volume(), ref.volume())
        self.assertGreater(shoulder.grid_gap("lift", ref, required), 0)
        self.assertAlmostEqual(shoulder.grid_gap("lift", stock, required), 0)
        self.assertLess((stock ^ shoulder.pinion(drive.select())).volume(), 0.001)

    def test_bolt_connections_stay_in_stock(self):
        from scipy.ndimage import label

        # Deliberately leave just one passage across the intervening layer.
        cells = np.indices((17, 23, 21)).reshape(3, -1).T - [8, 11, 11]
        x, y, z = cells.T
        cells = cells[(z != -8) | ((x == 3) & (y == 0))]
        rho = np.full(len(cells), 0.05)
        result = shoulder.connect(cells, rho, P.turret_pitch)
        mask = np.zeros((17, 23, 21), bool)
        mask[tuple((cells[result == 1] + [8, 11, 11]).T)] = True
        self.assertTrue(mask[11, 11, 3])
        self.assertEqual(label(mask)[1], 1)
        self.assertLess(mask.sum(), len(cells) / 4)

    def test_reference_shoulder_access(self):
        self.assertEqual(
            shoulder.check.check_shoulder(
                {
                    "lift": links.lift(),
                    "turret": frame.turret(),
                    "pinion": drive.select().pinion(),
                }
            ),
            37,
        )
