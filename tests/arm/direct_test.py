"""Direct lift pins, spring travel and installed geometry."""

import math
import unittest

import numpy as np

from robot.arm import balance, spec
from robot.arm.trio import assembly, direct, direct_study


class DirectTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.active()
        cls.p = cls.arm.trio.direct
        cls.prints = list(direct.prints(cls.arm))

    def test_prints_and_captive_hardware(self):
        p = self.p
        self.assertEqual((p.shoulder, p.jaw, p.gap), (12, 4, 4))
        self.assertEqual(direct.BOLT.thread, "m4")
        self.assertAlmostEqual(1000 * direct.BOLT.thread_length, 8)
        self.assertIn(p.clamp_screw / 1000, direct.THREAD.lengths)
        self.assertEqual(len(self.prints), 4)
        for _, name, obj in self.prints:
            mesh = assembly.mesh(obj)
            self.assertTrue(np.all(mesh.extents < self.arm.trio.print_volume), name)
        nuts = 0
        for group, name, shape in direct.hardware(p):
            if name.endswith("nut"):
                nuts += 1
                # The whole nut must slide in from the open +X side.
                shape = shape.hull()
                shape = direct.M.batch_hull(
                    [shape, shape.translate((p.collar_width, 0, 0))]
                )
            for body, part, obj in self.prints:
                if group == body:
                    self.assertLess((shape ^ obj).volume(), 1e-6, (name, part))
        self.assertEqual(nuts, 6)

    def test_spring_work_and_travel(self):
        lift, crank = balance.slides(self.arm)
        rows = list(direct_study.travel(self.arm))
        self.assertEqual(lift.spring.count, 2)
        self.assertAlmostEqual(lift.pull(0).torque, 7.33, delta=0.01)
        self.assertFalse(crank.engaged)
        for row in rows:
            angle = math.radians(row["lift_deg"])
            eps = 1e-5
            slope = (lift.pull(angle + eps).length - lift.pull(angle - eps).length) / (
                2 * eps
            )
            self.assertAlmostEqual(
                row["assistance_Nm"], -2 * row["each_N"] * slope, places=6
            )
            self.assertLess(row["stiff_N"], lift.spring.stock.max_load)
            self.assertGreater(row["soft_N"], 0)
        self.assertLess(lift.pull(math.radians(108)).torque, 0)
        self.assertFalse(balance.slides(spec.load(split=True))[0].direct)

    def test_installed_gaps(self):
        results = direct_study.fit(self.arm)
        for key in (
            "coil",
            "bank",
            "forearm",
            "carrier",
            "tendon",
            "lift bridge",
            "elbow bridge",
        ):
            self.assertGreater(results[key][0], 2, (key, results[key]))
