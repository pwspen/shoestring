import unittest

from robot.arm import catalog
from robot.arm.spec import SpecError

CAT = catalog.load()


class CatalogTest(unittest.TestCase):
    def test_hook_spring_source_and_installed_ratings(self):
        stock = catalog.hook_springs()
        self.assertGreaterEqual(len(stock), 168)
        for part, s in stock.items():
            self.assertGreater(s.max_length, s.free, part)
            self.assertGreater(s.max_load, s.initial, part)
            self.assertGreater(s.outer, 2 * s.wire, part)
            self.assertGreater(min(s.pack, s.pack_usd, s.rate), 0, part)
        metric = stock["7678N404"]
        self.assertAlmostEqual(metric.free, 0.24)
        self.assertAlmostEqual(metric.rate, 889.6443, places=3)
        self.assertAlmostEqual(stock["7383N112"].pack_usd, 16.8)
        small = CAT.extensions["5667N15"]
        self.assertEqual((small.pack, small.pack_usd), (2, 18.15))
        self.assertAlmostEqual(small.rate, 1488.578, places=3)
        self.assertAlmostEqual(small.max_load, 183.311, places=3)
        large = CAT.extensions["5667N328"]
        self.assertAlmostEqual(large.rate, 1558.629, places=3)
        self.assertAlmostEqual(large.free, 0.1778)

    def test_two_bearing_sizes_share_a_housing(self):
        self.assertEqual(CAT.bearings["625"].outer, CAT.bearings["688"].outer)
        self.assertEqual(CAT.bearings["625"].width, CAT.bearings["688"].width)
        self.assertEqual(CAT.bearings["688"].bore, CAT.shoulder_bolts["s8"].shoulder)
        self.assertEqual(CAT.bearings["625"].bore, CAT.shoulder_bolts["s5"].shoulder)

    def test_shoulder_bolt_threads_exist(self):
        for bolt in CAT.shoulder_bolts.values():
            self.assertIn(bolt.thread, CAT.bolts)

    def test_seat_is_cut_under_the_bearing(self):
        sheet, bearing = CAT.sheets["al6061"], CAT.bearings["625"]
        self.assertAlmostEqual(CAT.seat(sheet, bearing), 0.0158)

    def test_pick_and_nearest(self):
        lengths = CAT.bolts["m3"].lengths
        self.assertEqual(catalog.pick(lengths, 0.0511), 0.055)
        self.assertEqual(catalog.pick(lengths, 0.0511, at_least=False), 0.05)
        self.assertEqual(
            catalog.nearest(CAT.spacers["m8"].lengths, 0.01499, 0.0005), 0.015
        )
        with self.assertRaises(SpecError):
            catalog.pick(lengths, 1.0)
        with self.assertRaises(SpecError):
            catalog.nearest(lengths, 0.0129, 0.0005)

    def test_bolt_mass_grows_with_length(self):
        m3 = CAT.bolts["m3"]
        self.assertGreater(m3.mass(0.05), m3.mass(0.01))
        self.assertAlmostEqual(m3.mass(0.05), 0.0005 + 0.0555 * 0.05)

    def test_motors(self):
        gim = CAT.motors["gim8108"]
        assert gim.output_holes and gim.housing_holes and gim.boss
        self.assertEqual((gim.output_holes.count, gim.output_holes.circle), (6, 0.025))
        self.assertEqual(
            (gim.housing_holes.count, gim.housing_holes.circle), (8, 0.092)
        )
        self.assertFalse(gim.hollow)
        self.assertEqual(CAT.motors["sts3215"].body, (0.0452, 0.0247, 0.035))
