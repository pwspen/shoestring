"""Bench-only finger geometry and taut-cord kinematics."""

import unittest
from math import radians, tan

from robot.arm.finger import strap_cad as c
from robot.arm.finger import strap_route as route
from robot.arm.finger.strap_print import assembly, mesh, pieces


class StrapFingerTest(unittest.TestCase):
    def test_print_solids(self):
        for name, solid in pieces():
            part = mesh(solid)
            self.assertTrue(part.is_volume, name)
            self.assertEqual(part.body_count, 1, name)

    def test_free_span(self):
        for degree in range(96):
            a = radians(degree)
            self.assertGreater(route.span(a), 0.003)
            self.assertGreater(route.arm(a), 0.006)
            derivative = (route.pull(a + 1e-6) - route.pull(a - 1e-6)) / 2e-6
            self.assertAlmostEqual(derivative, route.arm(a))
        self.assertAlmostEqual(
            route.pull(radians(95)) + route.pull(radians(90)), 0.03528, places=5
        )
        self.assertLess(route.extension(radians(90), 0.042, 0.040), 0.26)

    def test_open_blocked_and_closed(self):
        for root, tip in [(0, 0), (95, 0), (0, 90), (95, 90)]:
            parts = {name: m for name, _, m in assembly(root, tip)}
            for name in ("base", "link0", "link1", "pad0", "pad1"):
                self.assertLess((parts["cord"] ^ parts[name]).volume(), 0.005)
            for i, (parent, angle) in enumerate([("base", root), ("link0", tip)]):
                spring = parts[f"return{i}"]
                self.assertEqual(len(spring.decompose()), 1)
                for link in (parent, f"link{i}"):
                    self.assertLess((spring ^ parts[link]).volume(), 0.005)
                # Both barrels fill their seat centres, even with one joint blocked.
                for x, turn in [
                    (-16 if i else -50, 0),
                    (26 if i else 16, angle),
                ]:
                    probe = (
                        c.disc(x, c.EYE, 1, 1)
                        .rotate((0, 0, -turn))
                        .translate((i * c.PITCH, 0, 0))
                        .rotate((0, 0, -root * i))
                    )
                    self.assertLess((probe - spring).volume(), 1e-5)

    def test_object_on_both_pads(self):
        parts = {name: m for name, _, m in assembly(38, 65)}
        rod = c.disc(c.PITCH - 32 * tan(radians(32.5)), -32, 20, 15).rotate((0, 0, -38))
        for pad in ["pad0", "pad1"]:
            self.assertLess(parts[pad].min_gap(rod, 1), 0.03)
        self.assertGreater(parts["cord"].min_gap(rod, 5), 4)
