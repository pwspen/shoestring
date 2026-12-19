"""Tool-face contract, extraction, fastener seating and the compliant beam estimate."""

import json
import math
import unittest
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from robot.arm import (
    catalog,
    hand,
    routing,
    spec,
    tool,
    tool_drawing,
    wrist_cad,
    wrist_study,
)


class ToolTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.load()
        cls.t = cls.arm.tripod
        cls.bare = wrist_study.Screen(cls.arm, attached=False)
        cls.loaded = wrist_study.Screen(cls.arm)

    def test_exchange(self):
        self.assertEqual(set(self.bare.digits), set())
        self.assertLessEqual(
            {
                "wrist_reader_reserve",
                "wrist_socket0",
                "wrist_socket1",
                "wrist_socket2",
                "power_can",
                "register_shank",
                "wrist_hub",
            },
            self.bare.palm.keys(),
        )
        self.assertNotIn("shoe", self.bare.palm)
        wrist_study.check_change(self.loaded, self.bare)
        pitch, side = self.t.axis_limits
        for p, d in [(pitch, 0), (-pitch, 0), (0, side), (0, -side)]:
            wrist_study.verify(self.t, self.bare.gaps(*np.radians([p, d])))

    def assert_bears(self, part, seat, direction):
        # Move 10 µm into the seating face. A line contact, loose stop or
        # unsupported nut fails even if the nominal solids don't intersect.
        step = 1e-5
        area = (part.translate((direction * step, 0, 0)) ^ seat).volume() / step
        self.assertGreater(area, 1e-6)

    def test_clamped_plates(self):
        f, p = self.loaded.fork, self.loaded.palm
        for name in (*f, *p):
            self.assertFalse(
                name.startswith(("wrist_lock", "wrist_key", "tab_key", "boss"))
            )

        def joint(parts, name, plate, rib, direction):
            with self.subTest(name=name):
                self.assert_bears(parts[name + "_head"], parts[plate], direction)
                self.assert_bears(parts[name + "_nut"], parts[rib], -direction)
                self.assert_bears(parts[rib], parts[plate], -direction)

        self.assertNotIn("line_guide", f)
        for i in range(3):
            for side in (-1, 1):
                # Both ends of the upper bar have a bracket. Only the
                # outboard land carries one on each lower bar.
                if i == 0:
                    guide = f[f"wrist_bracket0_{-side}"]
                elif (i, side) in ((1, 1), (2, -1)):
                    guide = f[f"wrist_bracket{i}_{side}"]
                else:
                    guide = f[f"wrist_washer{i}"]
                self.assert_bears(guide, f["wrist_cartridge"], -1)
                name = f"wrist_station{i}_{side}"
                self.assert_bears(f[name + "_head"], guide, -1)
                self.assert_bears(f[name + "_nut"], f["wrist_collar"], 1)
            self.assert_bears(p[f"wrist_hub{i}_head"], p["thrust_disk"], -1)
            self.assert_bears(f[f"wrist_hub{i}_head"], f["wrist_seat"], 1)
        self.assert_bears(p["wrist_hub"], p["anchor"], 1)
        self.assert_bears(p["thrust_disk"], p["anchor"], -1)
        for i in range(3):
            for j in range(2):
                self.assert_bears(p[f"ferrule{i}_{j}_head"], p[f"wrist_socket{i}"], -1)
                self.assert_bears(p[f"ferrule{i}_{j}_nut"], p["anchor"], 1)
            self.assert_bears(p[f"wrist_socket{i}"], p["anchor"], -1)
        for i in range(4):
            for j in range(2 if i < 2 else 1):
                joint(p, f"web{i}_{j}", "shoe", f"web{i}", 1)

    def test_through_bolt_stack(self):
        p = self.loaded.palm
        for i in range(4):
            prefix = f"mount{i}_"
            self.assert_bears(p[prefix + "head"], p["shoe"], -1)
            self.assert_bears(p[prefix + "spacer"], p["shoe"], 1)
            self.assert_bears(p[prefix + "spacer"], p["anchor"], -1)
            self.assert_bears(p[prefix + "nut"], p["anchor"], 1)
            # The reliefs must leave a complete land around the mounting hole.
            nut = p[prefix + "nut"]
            step = 1e-5
            patch = (nut.translate((step, 0, 0)) ^ p["anchor"]).volume() / step
            flats = catalog.load().bolts["m3"].nut[0]
            expected = (
                math.sqrt(3) / 2 * flats**2
                - math.pi * (tool.pattern(self.t)[i].diameter / 2) ** 2
            )
            self.assertAlmostEqual(patch, expected, delta=0.1e-6)
            self.assertLess(
                p[prefix + "shank"].bounding_box()[0],
                p[prefix + "nut"].bounding_box()[0],
            )
        self.assert_bears(p["register_head"], p["anchor"], 1)
        self.assert_bears(p["register_nut"], p["anchor"], -1)
        self.assertGreaterEqual(
            p["register_shank"].bounding_box()[3] - tool.face(self.t),
            self.t.key_projection,
        )

    def test_pattern(self):
        blank = tool.blank(self.arm)
        self.assertEqual(blank.holes, tool.pattern(self.t))
        self.assertEqual(len(blank.holes), 5)
        expected = {(-16, -16), (-16, 16), (16, -16), (16, 16), (0, -16)}
        self.assertEqual({tuple(1000 * x for x in h.at) for h in blank.holes}, expected)
        for name in ("anchor", "shoe"):
            part = next(
                s.sheet.sheet for s in self.loaded.bodies["hand"] if s.name == name
            )
            self.assertLessEqual(set(blank.holes), set(part.holes))
        with TemporaryDirectory() as tmp:
            path = Path(tmp)
            wrist_cad.template(self.arm, path)
            self.assertEqual(
                json.loads((path / "blank.json").read_text())["expect"]["bodies"], 1
            )
            self.assertEqual((path / "blank.dxf").read_text().count("CIRCLE"), 5)
        drawing = Path(__file__).resolve().parents[2] / "hardware" / "tool.svg"
        self.assertEqual(drawing.read_text(), tool_drawing.drawing(self.arm))

    def test_connector_sweep(self):
        lo, hi = np.radians(self.t.finger_range)
        closed = np.array(list(routing.couplers(self.arm, [lo] * 3)))
        opened = np.array(list(routing.couplers(self.arm, [hi] * 3)))
        swept = np.array(list(routing.couplers(self.arm)))
        np.testing.assert_allclose(closed[:, 0], swept[:, 0])
        np.testing.assert_allclose(opened[:, 1], swept[:, 1])
        np.testing.assert_allclose(
            np.linalg.norm(opened - closed, axis=2), self.t.finger_radius * (hi - lo)
        )
        bad = replace(self.arm, tripod=replace(self.t, link_length=0.040))
        with self.assertRaisesRegex(spec.SpecError, "bend"):
            list(routing.couplers(bad))

    def test_flexibility(self):
        t = replace(self.t, toe_depth=self.t.flex_depth)
        length = self.arm.claw_tip[0] - t.root_end
        # Euler-Bernoulli cantilever of constant rectangular cross section.
        expected = 4 * length**3 / (t.flex_young * t.flex_width * t.flex_depth**3)
        self.assertTrue(
            math.isclose(hand.flexibility(replace(self.arm, tripod=t)), expected)
        )
        self.assertGreater(hand.flexibility(self.arm), expected)
