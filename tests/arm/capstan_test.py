"""The lift and elbow use the same cable hardware and different carriers."""

import json
import math
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from robot.arm import cad, capstan, catalog, parts, spec

ARM = spec.load()
C = ARM.capstan


class CapstanTest(unittest.TestCase):
    def test_two_physical_modules(self):
        bodies, hinges = parts.assembly(ARM, closed=True, mounted=True)
        self.assertFalse(any(h.closes for h in hinges))
        self.assertFalse(any("_rod" in name or "_crank" in name for name in bodies))
        for j in ARM.joints[1:3]:
            self.assertEqual(parts.torque_limits(ARM, j), (15, 44))
            self.assertAlmostEqual(parts.rotor(ARM, j), 4 * ARM.motors[j.motor].rotor)

        def drum(link):
            return {
                s.name: (s.size, s.mass, s.sheet.sheet if s.sheet else None)
                for s in bodies[link]
                if s.name.startswith(
                    (
                        "drum_fixed",
                        "drum_adjustable",
                        "drum_hub",
                        "drum_guide",
                        "tension",
                        "termination",
                    )
                )
            }

        self.assertEqual(drum("upper_arm"), drum("elbow_hub"))
        sleeves = [s for s in bodies["turret"] if s.name.endswith("_capstan_pinion")]
        self.assertEqual(len(sleeves), 2)
        self.assertEqual(sleeves[0].sheet.sheet, sleeves[1].sheet.sheet)
        self.assertAlmostEqual(
            math.dist(sleeves[0].at, sleeves[1].at),
            math.hypot(C.lift_span, 2 * C.plane),
        )

    def test_reversal_and_preload(self):
        a, b = capstan.tensions(C, 44)
        self.assertAlmostEqual(a, 714.286, places=3)
        self.assertAlmostEqual(b, 85.714, places=3)
        self.assertEqual(capstan.tensions(C, -44), (b, a))
        self.assertLess(a, catalog.load().capstan.cell_rating)
        for r in capstan.routes(ARM):
            self.assertTrue(5.46 < r.contact / math.tau < 5.49)
            self.assertAlmostEqual(r.contact + r.sector, (C.wraps + 1) * math.tau)
            self.assertGreater(r.sector, math.pi)
            self.assertGreater(capstan.traction(C, r), 22)
            self.assertLess(capstan.traction(replace(C, friction=0.05), r), 22)
            self.assertAlmostEqual(
                capstan.traction(replace(C, friction=math.log(a / b) / r.contact), r),
                22,
            )
            self.assertLess(r.takeup, C.stroke * C.drum / C.screw_radius)
            self.assertGreater(r.edge_margin, 0)
            self.assertLess(math.degrees(r.fleet), 0.4)
        wider = replace(ARM, capstan=replace(C, wraps=C.wraps + 2))
        self.assertTrue(all(r.edge_margin < 0 for r in capstan.routes(wider)))

    def test_supports_and_bank(self):
        self.assertGreater(min(capstan.sweep(ARM).values()), 2)
        narrow = replace(ARM, capstan=replace(C, plane=0.060))
        self.assertLess(capstan.sweep(narrow)["elbow run 1 to bank"], 0)
        load = capstan.bearing_loads(ARM)
        stock = catalog.load().bearings
        self.assertGreater(load["elbow"], stock["688"].static_load)
        self.assertLess(max(load.values()), stock["6708"].static_load)
        self.assertGreater(load["lift"], load["elbow"])

    def test_exports(self):
        sheets = parts.sheets(ARM)
        for name in (
            "drum_fixed",
            "drum_adjustable",
            "pinion_adapter",
            "lift_side",
            "turret_base",
        ):
            self.assertEqual(
                sheets[name][0], 1 if name in ("lift_side", "turret_base") else 2
            )
        self.assertEqual(len(sheets["drum_adjustable"][1].windows), 6)
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / "new"
            cad.write(ARM, folder / "arm.json")
            for stem, n in (("arm", 2), ("pinion", 1)):
                commands = json.loads((folder / f"{stem}.json").read_text())["commands"]
                self.assertEqual(sum(s["command"] == "solid.coil" for s in commands), n)
            names = {p.stem for p in cad.write_sheets(ARM, folder)}
            self.assertFalse(names & {"crank", "pinion", "turret_u"})
            self.assertIn("drum_adjustable", names)
        bom = cad.bom(ARM)
        self.assertEqual(bom.count("## Shared capstan"), 1)
        self.assertIn("1 kN inline tension cell and spliced-eye pin | 4", bom)
        self.assertNotIn("POS6", bom)
