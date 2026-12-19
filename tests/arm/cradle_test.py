"""Assembly, load paths and tooling on the printed servo holder."""

import unittest
from dataclasses import replace

import numpy as np
from manifold3d import Manifold

from robot.arm import spec
from robot.arm.bank import cradle_check
from robot.arm.bank.fixed import Fixed

ARM = spec.load()
BANK = ARM.bank_model
PARTS = {p.name: p.solid for p in BANK.stations[0]}


class CradleTest(unittest.TestCase):
    def test_pocket_and_back_plug(self):
        case = PARTS["STS3215"]
        holder = PARTS["Saddle"]
        low, high = np.array(case.bounding_box()).reshape(2, 3)
        center = (low + high) / 2
        plug = np.array(PARTS["Connector"].bounding_box()).reshape(2, 3)
        np.testing.assert_allclose(plug.mean(axis=0)[[0, 2]], center[[0, 2]])
        self.assertEqual(plug[1, 1], low[1])
        self.assertAlmostEqual(PARTS["Spindle"].bounding_box()[1], high[1])
        # Every wall stops a lateral shift just past the fit allowance.
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            for gap in (0.19, 0.21):
                shifted = case.translate((gap * dx, gap * dy, 0))
                self.assertEqual((holder ^ shifted).volume() > 0.01, gap > 0.2)
        for name, dz in (("Saddle", -0.1), ("Servo_clamp", 0.1)):
            self.assertLess(abs((PARTS[name] ^ case).volume()), 1e-6)
            self.assertGreater((PARTS[name] ^ case.translate((0, 0, dz))).volume(), 10)

    def test_anchor_stack(self):
        c = BANK.cradle
        x, y, z = c.anchor
        plate = BANK.fixed[0].solid
        holder = PARTS["Saddle"]
        self.assertAlmostEqual(holder.bounding_box()[2], BANK.layout.plate_top)
        self.assertAlmostEqual(PARTS["Anchor_nut"].bounding_box()[5], 0)
        self.assertLess(PARTS["Anchor_bolt"].bounding_box()[2], -c.thick)
        # A bolt passes through both parts, but the head cannot follow it.
        for part in (plate, holder):
            for radius in (1.5, 2.75):
                gauge = Manifold.cylinder(z, radius).translate((x, y, 0))
                self.assertEqual((part ^ gauge).volume() > 1, radius > 1.5)
        self.assertGreater((holder ^ plate.translate((0, 0, 0.1))).volume(), 30)
        for i in range(2):
            bolt = PARTS[f"Clamp_bolt_{i}"]
            nut = PARTS[f"Clamp_nut_{i}"]
            self.assertLess(bolt.bounding_box()[2], nut.bounding_box()[2])
            self.assertLess((bolt ^ holder).volume(), 1e-6)

    def test_nut_and_tool_access(self):
        cradle_check.access(BANK)
        for change in ({"slot_fit": 0.0005}, {"boss": 0.006}):
            trial = replace(ARM.bank, cradle=replace(ARM.bank.cradle, **change))
            with self.assertRaisesRegex(spec.SpecError, "nut slots"):
                Fixed(replace(ARM, bank=trial))
        trial = replace(ARM.bank, cradle=replace(ARM.bank.cradle, socket=0.016))
        with self.assertRaisesRegex(spec.SpecError, "Nut_socket"):
            cradle_check.access(Fixed(replace(ARM, bank=trial)))
