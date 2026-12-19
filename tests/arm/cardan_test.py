"""Fit checks for supplied shaft lengths, hub clamping and trial articulation."""

import unittest
from dataclasses import replace

import numpy as np

from robot.arm import cardan, catalog, spec, wrist_study


class CardanTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.load()
        cls.t = cls.arm.tripod
        cls.stock = catalog.load().cardan
        cls.screen = wrist_study.Screen(cls.arm, attached=False)

    def test_stock_shafts_and_contact_faces(self):
        wrist_study.check_mount(self.screen)
        for side, group in enumerate((self.screen.fork, self.screen.palm)):
            stock = self.stock
            self.assertAlmostEqual(cardan.engagement(self.t, side), stock.socket_depth)
            shaft = group["wrist_d_shaft"]
            lo, hi = np.reshape(shaft.bounding_box(), (2, 3))
            self.assertAlmostEqual(hi[0] - lo[0], stock.lengths[side])
            self.assertAlmostEqual(hi[side + 1], stock.diameter / 2 - stock.flat_depth)
            self.assertAlmostEqual(lo[side + 1], -stock.diameter / 2)
            back = "thrust_disk" if side else "wrist_cartridge"
            for sign, seat in ((1, back), (-1, "wrist_yoke")):
                # Both ends bottom on metal. Compression need not be held by screw friction.
                dx = sign * (1 if side else -1) * self.t.running
                self.assertGreater(
                    (shaft.translate((dx, 0, 0)) ^ group[seat]).volume(), 1e-9
                )
            for name in ("wrist_hub_set0", "wrist_hub_set1", "wrist_joint_set"):
                screw = group[name]
                self.assertLess(screw.min_gap(shaft, self.t.running), 1e-7)
                step = -np.eye(3)[side + 1] * self.t.running
                self.assertGreater(
                    (screw.translate(tuple(step)) ^ shaft).volume(), 1e-10
                )

    def test_bad_shaft_stack_requires_redesign(self):
        for changed in (
            replace(self.t, anchor=self.t.anchor + 0.001),
            replace(self.t, fan=self.t.fan - 0.001),
        ):
            with self.assertRaisesRegex(spec.SpecError, "stock shaft"):
                cardan.install(replace(self.arm, tripod=changed), [], [])

    def test_two_hubs_one_coupling(self):
        screen = self.screen
        stock = self.stock
        total = sum(s.mass for s in screen.bodies["carrier"])
        for i, body in enumerate(("forearm", "hand")):
            solids = {s.name: s for s in screen.bodies[body]}
            self.assertAlmostEqual(solids["wrist_d_shaft"].mass, stock.masses[i])
            self.assertAlmostEqual(solids["wrist_hub"].mass, stock.hub_mass)
            total += solids["wrist_yoke"].mass + solids["wrist_joint_set"].mass
        self.assertAlmostEqual(total, stock.mass)
        for deg in range(-80, 81, 5):
            yoke = screen.fork["wrist_yoke"]
            for part in screen.cross.values():
                self.assertLess((yoke ^ part.rotate((0, -deg, 0))).volume(), 1e-12)

    def test_load_screen_and_overtravel(self):
        reference = spec.load(wide=False)
        p, d = wrist_study.pose(reference.tripod.tilt, 235)
        reaction = wrist_study.workload(reference, p, d)
        self.assertGreater(reaction["peak_roll_Nm"], 0.5)
        self.assertGreater(reaction["peak_side_N"], 20)
        self.assertLess(
            wrist_study.Screen(reference, attached=False).gaps(
                *wrist_study.pose(55, 180)
            )["wrist_margin_deg"],
            0,
        )
