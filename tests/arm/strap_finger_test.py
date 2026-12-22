"""Bench-only finger geometry and taut-cord kinematics."""

import unittest
from math import radians, tan

from robot.arm.finger import strap_cad as c
from robot.arm.finger import strap_route as route
from robot.arm.finger.strap_print import assembly, mesh, pieces


class FilamentFingerTest(unittest.TestCase):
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
        for angle, seats, expected in [
            (95, c.ROOT_SEATS, 0.168),
            (90, c.TIP_SEATS, 0.277),
        ]:
            span = (seats[1] - seats[0] - 2 * c.GRIP) / 1000
            self.assertAlmostEqual(
                route.extension(radians(angle), span, span / 1.02),
                expected,
                delta=0.001,
            )

    def test_open_blocked_and_closed(self):
        for root, tip in [(0, 0), (95, 0), (0, 90), (95, 90)]:
            parts = {name: m for name, _, m in assembly(root, tip)}
            for name in ("base", "link0", "link1", "pad0", "pad1"):
                self.assertLess((parts["cord"] ^ parts[name]).volume(), 0.005)
            for i, parent in enumerate(("base", "link0")):
                spring = parts[f"return{i}"]
                self.assertEqual(len(spring.decompose()), 1)
                # Each cap and jaw should indent the filament equally at all angles.
                for side, link in enumerate((parent, f"link{i}")):
                    for jaw in (link, f"cap{i}{side}"):
                        self.assertAlmostEqual(
                            (spring ^ parts[jaw]).volume(), 0.795, delta=0.01
                        )
                    self.assertTrue((spring ^ parts[f"clamp{i}{side}"]).is_empty())

    def test_foot_and_independent_tip_lanes(self):
        parts = {name: m for name, _, m in assembly(95, 90, twin=True)}
        for name, part in parts.items():
            if name != "foot":
                self.assertLess((part ^ parts["foot"]).volume(), 0.001, name)
            if name.startswith(("pad", "link", "pivot", "stop")):
                self.assertGreater(part.bounding_box()[2], c.BED + 10)
        for name in ("return0", "return1", "cord", "clamp10", "clamp11", "pivot1"):
            self.assertTrue((parts["extra"] ^ parts[name]).is_empty())
        for name in ("link0", "link1", "cap10", "cap11"):
            self.assertAlmostEqual(
                (parts["extra"] ^ parts[name]).volume(), 0.795, delta=0.01
            )

    def test_coupon_matches_the_grip(self):
        from robot.arm.finger.strap_print import clamp_screw

        screw = clamp_screw(0)
        for part in (c.cap(), c.clamp_coupon()):
            self.assertLess((part ^ screw).volume(), 0.001)
        self.assertLess((c.cap() ^ c.clamp_coupon()).volume(), 0.001)

    def test_object_on_both_pads(self):
        parts = {name: m for name, _, m in assembly(38, 65)}
        rod = c.disc(c.PITCH - 32 * tan(radians(32.5)), -32, 20, 15).rotate((0, 0, -38))
        for pad in ["pad0", "pad1"]:
            self.assertLess(parts[pad].min_gap(rod, 1), 0.03)
        self.assertGreater(parts["cord"].min_gap(rod, 5), 4)
