import unittest
from collections import Counter
from dataclasses import replace
from unittest.mock import patch

from robot.arm import cad, catalog, fasteners, hubs, parts, spec

ARM = spec.linkage(spec.load())  # archived linkage regression
STOCK = catalog.load()


class FastenersTest(unittest.TestCase):
    def test_kit_counts_and_study_are_separate_from_claw(self):
        report = fasteners.report(ARM)
        for row in (
            "M2 × 6 socket head | 0 | 6 | 6",
            "M2 × 8 socket head | 0 | 6 | 6",
            "M3 × 10 socket head | 24 | 1 | 25",
            "M4 × 16 socket head | 2 | 0 | 2",
            "M4 × 20 socket head | 6 | 0 | 6",
            "M4 nyloc | 8 | 0 | 8",
            "M3 × 16 socket head | 16 | 12 | 28",
            "M3 × 40 socket head | 6 | 0 | 6",
            "M3 × 55 socket head | 6 | 0 | 6",
            "M3 × 65 socket head | 4 | 0 | 4",
            "M3 nyloc | 3 | 0 | 3",
            "M6 nyloc | 2 | 0 | 2",
            "Ø6 × Ø12 × 0.5 shim | 12 | 0 | 12",
            "DIN 471 A8 external circlip | 2 | 0 | 2",
            "Ø8 × Ø10 × 0.5 shim | 2 | 0 | 2",
            "Ø8 g6 × 70 ground steel shaft | 1 | 0 | 1",
            "bearing 688 | 4 | 0 | 4",
            "Ø8 g6 × 38 ground steel shaft | 1 | 0 | 1",
            "M3 × 8 socket head | 0 | 3 | 3",
            "M3 × 6 socket head | 0 | 3 | 3",
            "M3 × 20 socket head | 0 | 5 | 5",
            "Ø2.5 × 16.5 steel finger pin | 0 | 6 | 6",
            "Ø2.5 × 11.6 steel finger pin | 0 | 2 | 2",
            "M2 plain hex nut | 0 | 6 | 6",
            "M3 × 12 socket head | 0 | 6 | 6",
            "M3 plain hex nut | 0 | 30 | 30",
            "M3 × 35 socket head | 0 | 6 | 6",
            "M3 × 50 socket head | 0 | 12 | 12",
            "Ø3.2 × Ø6 × 6 plain spacer | 0 | 4 | 4",
            "Ø4 × 16 cross pin | 0 | 6 | 6",
            "Ø5 × 16 axle | 0 | 6 | 6",
        ):
            self.assertIn(row, report)
        self.assertNotIn("Ø2 × 8 steel pin", report)
        kits, separate = report.split("## Separate purchases")
        self.assertNotRegex(report, "pitch pin|yaw trunnion|forearm yoke|bearing 625")
        self.assertNotIn("carbon shaft", report)
        self.assertNotIn("TBD", kits)
        self.assertNotIn("Ø5 × 40 shoulder", report)
        self.assertNotIn("M4 × 55 socket head", separate)
        self.assertIn("216-3M-09 HOLD | 1", separate)
        self.assertIn("25-3M09M8FA6 pulley HOLD | 1", separate)
        self.assertNotIn("626", report)
        self.assertIn("9.6 N/mm | 4", separate)
        self.assertIn("M6 × 12 countersunk | 6", separate)
        self.assertNotIn("M4 flush head", separate)
        self.assertNotRegex(report, "chock|pan dog|Split aluminium collar")
        self.assertNotIn("low head TBD | 4", separate)
        self.assertNotIn("M3 socket head TBD", separate)
        self.assertIn("M4 axle, nuts and spacing sleeves HOLD | 3", separate)
        bom = cad.bom(ARM)
        self.assertIn("shoulder s5 x 0.040 | 1", bom)
        self.assertIn("bolt m3 x 0.016 | 16", bom)
        self.assertNotIn("bolt m2 x", bom)

    def test_editing_kits_regroups_exact_sizes_only(self):
        kit = catalog.Kit(sockets={"m3": (0.016,), "m6": (0.012,)})
        stock = replace(STOCK, kits={"Trial": kit, "Overlap": kit})
        with patch.object(catalog, "load", return_value=stock):
            report = fasteners.report(ARM)
        targets, extra = report.split("## Separate purchases")
        self.assertIn("## Trial", targets)
        self.assertNotIn("## Overlap", targets)
        self.assertEqual(report.count("M3 × 16 socket head"), 1)
        self.assertIn("M3 × 16 socket head | 16 | 12 | 28", targets)
        self.assertIn("M3 × 10 socket head", extra)
        self.assertIn("M6 × 12 countersunk", extra)
        self.assertIn("M3 nyloc", extra)
        with self.assertRaises(spec.SpecError):
            replace(STOCK, kits={"Bad": catalog.Kit(sockets={"m3": (0.0155,)})})

    def test_spacer_stock_matches_installed_sleeves(self):
        bodies, _ = parts.assembly(ARM, closed=True, mounted=True)
        installed = Counter(
            s.size[2]
            for name in ("elbow_hub", "elbow_flex_crank")
            for s in bodies[name]
            if s.name.endswith(("_sleeve0", "_sleeve1"))
        )
        cuts = {w: len(uses) for w, uses in parts.spacer_cuts(ARM).items()}
        self.assertEqual(installed, cuts)
        self.assertEqual(cuts, {0.002: 2, 0.003: 8, 0.006: 2, 0.025: 2})
        stock = parts.spacer_stock(ARM)
        self.assertIn("90 mm finished, allow 94.2 mm plus kerf", stock.where)
        self.assertEqual(parts.items(ARM).count(stock), 1)

    def test_tapped_strap_rejects_short_threads_and_cable_overlap(self):
        m3 = replace(STOCK.bolts["m3"], lengths=(0.050, 0.060, 0.065))
        with (
            patch.object(
                catalog,
                "load",
                return_value=replace(STOCK, bolts=STOCK.bolts | {"m3": m3}),
            ),
            self.assertRaisesRegex(spec.SpecError, "shoulder strap engagement"),
        ):
            hubs.layout(ARM)
        crank = replace(ARM.balance.crank, lane=-0.026)
        with self.assertRaisesRegex(spec.SpecError, "fouls crank cable"):
            hubs.layout(replace(ARM, balance=replace(ARM.balance, crank=crank)))
