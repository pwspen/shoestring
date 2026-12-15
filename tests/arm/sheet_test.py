import math
import unittest
from dataclasses import replace

from robot.arm import sheet


def square(side: float, corner: float = 0.0, **kw) -> sheet.Sheet:
    h = side / 2
    return sheet.Sheet(
        "sq", "al6061", 0.006, 2700, ((-h, -h), (h, -h), (h, h), (-h, h)), corner, **kw
    )


def wrapped(holes: tuple[sheet.Hole, ...], edge: float) -> sheet.Sheet:
    return sheet.Sheet(
        "w", "al6061", 0.006, 2700, *sheet.wrap(holes, edge), holes=holes
    )


class SheetTest(unittest.TestCase):
    def test_area_of_a_filleted_square_with_a_hole(self):
        plain = square(0.1)
        self.assertAlmostEqual(plain.area, 0.01)
        rounded = square(0.1, 0.01)
        self.assertAlmostEqual(rounded.area, 0.01 - 4 * 0.01**2 * (1 - math.pi / 4))
        holed = square(0.1, holes=(sheet.Hole((0.0, 0.0), 0.02),))
        self.assertAlmostEqual(holed.area, 0.01 - math.pi * 0.01**2)
        self.assertAlmostEqual(plain.mass, 0.01 * 0.006 * 2700)

    def test_centroid_subtracts_holes_for_either_winding(self):
        plate = square(0.1, holes=(sheet.Hole((0.03, 0.0), 0.02),))
        removed = math.pi * 0.01**2
        expected = -0.03 * removed / plate.area
        self.assertAlmostEqual(plate.centroid[0], expected)
        self.assertAlmostEqual(
            replace(plate, outline=plate.outline[::-1]).centroid[0], expected
        )

    def test_segments_alternate_arcs_and_lines(self):
        kinds = [s[0] for s in square(0.1, 0.01).segments()]
        self.assertEqual(kinds, ["arc", "line"] * 4)
        # Each arc is a quarter turn counter-clockwise, its middle on the corner's diagonal.
        for seg in square(0.1, 0.01).segments():
            if seg[0] == "arc":
                _, c, r, a0, a1, mid = seg
                self.assertAlmostEqual(r, 0.01)
                self.assertAlmostEqual((a1 - a0) % (2 * math.pi), math.pi / 2)
                self.assertAlmostEqual(math.dist(mid, c), r)
                self.assertAlmostEqual(abs(mid[0]), 0.05 - 0.01 + 0.01 / math.sqrt(2))

    def test_a_radius_too_big_for_its_edges_shrinks(self):
        tiny = square(0.01, 0.02)
        for seg in tiny.segments():
            if seg[0] == "arc":
                self.assertAlmostEqual(seg[2], 0.005)
        self.assertAlmostEqual(tiny.area, math.pi * 0.005**2)  # four quarter circles

    def test_disc(self):
        disc = sheet.Sheet("d", "al6061", 0.006, 2700, disc=0.048)
        self.assertAlmostEqual(disc.area, math.pi * 0.024**2)
        self.assertEqual(disc.segments(), [("circle", (0.0, 0.0), 0.024)])

    def test_dxf_lists_every_entity_in_mm(self):
        part = square(0.1, 0.01, holes=(sheet.Hole((0.02, 0.0), 0.0034, "tap", "M3"),))
        text = sheet.dxf(part)
        self.assertEqual(text.count("\nLINE\n"), 4)
        self.assertEqual(text.count("\nARC\n"), 4)
        self.assertEqual(text.count("\nCIRCLE\n"), 1)
        self.assertIn("\nTAP\n", text)
        self.assertIn("\n20.0000\n", text)  # the hole's x in mm
        self.assertTrue(text.endswith("EOF\n"))

    def test_placed_maps_into_the_link_frame(self):
        part = square(0.1)
        xz = sheet.Placed(part, "XZ", 0.02, (1.0, 0.5), mirror=True)
        self.assertEqual(xz.to_link((0.03, 0.01)), (0.97, 0.023, 0.51))
        self.assertEqual(xz.size, (0.1, 0.006, 0.1))
        xy = sheet.Placed(part, "XY", -0.01)
        self.assertEqual(xy.centre, (0.0, 0.0, -0.007))

    def test_wrap_rounds_the_holes_at_the_edge_radius(self):
        side, edge = 0.04, 0.006
        holes = tuple(sheet.Hole((x, y), 0.0034) for x in (0, side) for y in (0, side))
        plate = wrapped(holes, edge)
        removed = 4 * math.pi * 0.0017**2
        full = side**2 + 4 * side * edge + math.pi * edge**2
        self.assertAlmostEqual(plate.area + removed, full, places=12)
        # One arc per pad, each a quarter turn about its hole.
        arcs = [s for s in plate.segments() if s[0] == "arc"]
        self.assertEqual(len(arcs), 4)
        for h in holes:
            self.assertAlmostEqual(min(math.dist(a[1], h.at) for a in arcs), 0)
        for _, _, r, a0, a1, _ in arcs:
            self.assertAlmostEqual(r, edge)
            self.assertAlmostEqual((a1 - a0) % math.tau, math.pi / 2)
        # A hole inside the rope changes nothing.
        inner = holes + (sheet.Hole((0.02, 0.02), 0.01),)
        self.assertEqual(wrapped(inner, edge).outline, plate.outline)

    def test_wrap_skips_holes_on_a_straight_run(self):
        holes = tuple(sheet.Hole((u, 0.0), 0.0034) for u in (0.0, 0.018, 0.036))
        strap = wrapped(holes, 0.0066)
        kinds = [s[0] for s in strap.segments()]
        self.assertEqual(kinds, ["arc", "line", "arc", "line"])
        removed = 3 * math.pi * 0.0017**2
        stadium = 2 * 0.0066 * 0.036 + math.pi * 0.0066**2
        self.assertAlmostEqual(strap.area + removed, stadium)

    def test_wrap_gives_a_wide_hole_half_the_edge_as_wall(self):
        seat = sheet.Hole((0.0, 0.0), 0.016, "seat")
        pin = sheet.Hole((0.05, 0.0), 0.0042, "tap")
        plate = wrapped((seat, pin), 0.0066)
        radii = {plate.radius(i) for i in range(len(plate.outline))}
        self.assertEqual(radii, {0.0066, 0.008 + 0.0033})
        lo, hi = plate.bounds
        # Vertices stand at most 0.9 % of a radius outside the pads.
        self.assertAlmostEqual(lo[0], -0.0113, delta=0.0113 * 0.009)
        self.assertAlmostEqual(hi[0], 0.05 + 0.0066, delta=0.0066 * 0.009)

    def test_wrap_can_visit_a_large_central_pad_twice(self):
        holes = tuple(
            sheet.Hole((x, 0), d)
            for x, d in ((-0.024, 0.0034), (0, 0.040), (0.042, 0.0034))
        )
        arcs = [s for s in wrapped(holes, 0.0066).segments() if s[0] == "arc"]
        self.assertCountEqual([round(s[1][0], 6) for s in arcs], [-0.024, 0, 0, 0.042])
        self.assertAlmostEqual(sum((s[4] - s[3]) % math.tau for s in arcs), math.tau)

    def test_circle_holes(self):
        holes = sheet.circle_holes(6, 0.025, 0.0034)
        self.assertEqual(len(holes), 6)
        for h in holes:
            self.assertAlmostEqual(math.hypot(*h.at), 0.0125)
