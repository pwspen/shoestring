import math
import unittest
from dataclasses import replace

from robot.arm import sheet


def square(side: float, corner: float = 0.0, **kw) -> sheet.Sheet:
    h = side / 2
    return sheet.Sheet(
        "sq", "al6061", 0.006, 2700, ((-h, -h), (h, -h), (h, h), (-h, h)), corner, **kw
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

    def test_circle_holes(self):
        holes = sheet.circle_holes(6, 0.025, 0.0034)
        self.assertEqual(len(holes), 6)
        for h in holes:
            self.assertAlmostEqual(math.hypot(*h.at), 0.0125)
