import csv
import json
import math
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import trimesh

from robot.arm import clearance, spec
from robot.arm.bank import check, fit, frame
from robot.arm.bank.__main__ import calibration, generate
from robot.arm.bank.cartridge import cartridge
from robot.arm.bank.layout import Layout

ARM = spec.load()


def variant(**kwargs):
    return replace(ARM, bank=replace(ARM.bank, **kwargs))


class BankTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.selected, cls.trials = fit.solve(ARM)

    def test_common_ring(self):
        l = self.selected.layout
        self.assertFalse(l.forward)
        self.assertGreaterEqual(self.selected.gap, 1)
        self.assertEqual({t.roll for t in self.trials}, {0, 90, -90})
        for t in self.trials:
            if t.roll or t.layout.forward or t.layout.angle < l.angle:
                self.assertLess(t.gap, 1)

        def shared(m):
            fixed = frame.frame(m)
            parts = cartridge(m, m.stroke / 2, m.turns / 2)
            return {
                p.name: p.steps
                for p in [*fixed, *parts]
                if p.name not in ("Winder", "Tendon")
            }

        expected = shared(l)
        for mix in (ARM.bank.pitches[::-1], (0.020,) * 8):
            result, _ = fit.solve(variant(pitches=mix))
            self.assertEqual(result.margins, self.selected.margins)
            for i, pitch in enumerate(mix):
                channel = result.layout.channel(i)
                self.assertEqual(pitch, channel.pitch)
                self.assertEqual(shared(channel), expected)
        self.assertGreater(check.removal(l, frame.frame(l)), 0.6)
        # Independent volume from the SolidCraft model.
        self.assertAlmostEqual(frame.frame(l)[0].solid.volume(), 66045.25, delta=100)

    def test_round_window_fits_at_rest_but_blocks_removal(self):
        l = self.selected.layout
        fixed = frame.frame(l)
        board = fixed[2]
        z = l.bank.pcb * 1000
        x, y, _ = l.point(l.stalk, l.v, l.magnet(l.stroke / 2))
        # A straight round hole clears the tilted stalk at the PCB plane.
        # Its outer edge catches the protruding tip when the PCB lifts.
        board.solid = fit.pin(x, y, z - 0.8, 12, 1.6) - fit.pin(x, y, z - 1, 6, 2)
        slide = next(p for p in cartridge(l, 0, 0) if p.name == "Slide")
        self.assertGreater(slide.solid.min_gap(board.solid, 1), 0.1)
        with self.assertRaisesRegex(spec.SpecError, "removal blocked"):
            check.removal(l, fixed)

    def test_arm_clearances_use_the_configured_bank(self):
        gaps = clearance.sweep(ARM)
        self.assertAlmostEqual(gaps["bank to fork axial"], 2.955, places=3)
        self.assertGreater(gaps["rod to bank"], 10)
        oversized = clearance.RearPack(ARM.bank.setback, ARM.bank.length, 0.115)
        self.assertLess(clearance.sweep(ARM, pack=oversized)["rod to bank"], 0)
        self.assertNotIn("rod to bank", clearance.sweep(variant(enabled=False)))
        self.assertLess(
            clearance.sweep(variant(setback=0.065))["bank to fork axial"], 0
        )
        self.assertTrue(any("bank" in key for key in clearance.folded_gaps(ARM)))
        self.assertTrue(any("bank" in key for key in clearance.roll_balance_gaps(ARM)))

    def test_smaller_count(self):
        t, _ = fit.solve(variant(pitches=(0.0215,) * 7))
        l = t.layout
        self.assertAlmostEqual(l.step * 7, 360)
        self.assertLess(l.angle, self.selected.layout.angle)
        self.assertLess(l.bank.diameter, ARM.bank.diameter)
        self.assertGreaterEqual(t.gap, 1)
        self.assertGreater(check.removal(l, frame.frame(l)), 0.7)

    def test_contacts_and_calibration(self):
        base = self.selected.layout
        for pitch in (0.020, 0.0225, 0.025):
            l = replace(base, pitch=pitch)
            self.assertAlmostEqual(l.turns * math.tau * l.radius, 170)
            self.assertAlmostEqual(l.walk, l.turns * 2.3)
            self.assertAlmostEqual(l.point(l.stalk, l.v, l.magnet(10))[2], 122)
            self.assertAlmostEqual(l.slider(0) - l.slider(l.stroke), 20)
            self.assertAlmostEqual(
                calibration(l)["mm_per_count"] * 4096, math.tau * l.radius
            )
            for dist in [0, 10, 20]:
                for turns in (0, l.turns / 2, l.turns):
                    start, touch, *_, end = l.path(dist, turns)
                    centre = np.array([l.exit + l.idler, 0, l.station])
                    shaft = l.point(
                        (turns - l.turns / 2) * l.lead, l.axis_v, l.drum(dist)
                    )
                    span = np.subtract(start, touch)
                    self.assertAlmostEqual(np.linalg.norm(centre - touch), l.idler)
                    self.assertAlmostEqual(np.dot(centre - touch, span), 0)
                    normal = np.subtract(start, shaft)
                    self.assertAlmostEqual(np.linalg.norm(normal), l.radius)
                    self.assertAlmostEqual(normal @ span, 0)
                    self.assertLess(end[0] + l.line / 2, l.bank.bore * 500)
                    fleet, approach = l.approach(dist, turns)
                    self.assertLess(abs(fleet), 2.75)
                    self.assertLess(abs(approach), 1.12)
                    self.assertEqual(np.sign(approach), np.sign(l.axis_v - l.radius))

    def test_rejects_out_of_envelope(self):
        for dims, reason in (
            ({"pitches": (0.020, 0.019, 0.021)}, "station 2"),
            ({"stroke": 0.029}, "coil bind"),
            ({"tilt": (24, 18)}, "tilt"),
            ({"pitches": (0.020, 0.020, 0.026)}, "station 3"),
            ({"pitches": (0.020,) * 2}, "three"),
            ({"pitches": (0.020,) * 9}, "neighbours"),
            ({"pitches": (0.020,) * 12}, "forks"),
        ):
            with (
                self.subTest(dims=dims),
                self.assertRaisesRegex(spec.SpecError, reason),
            ):
                fit.solve(variant(**dims))

    def test_nose_supports_tilted_seats(self):
        for angle in (8, 15.5, 20):
            l = Layout(ARM, angle, False, 0.024)
            nose, ring, board = frame.frame(l)
            radius = nose.steps[0]["params"]["radius"]
            self.assertLess(radius, ring.steps[0]["params"]["radius"])
            margin = ARM.bank.nose_margin * 1000
            # Project the circumference of the inclined seat onto the face.
            x, y, _ = l.point(l.u, l.v, l.along(l.u, frame.FRONT))
            phase = np.linspace(0, math.tau, 361)
            r = frame.SEAT_RADIUS
            edge = np.hypot(x + r * np.cos(phase) / l.c, y + r * np.sin(phase)).max()
            self.assertGreaterEqual(radius - edge, margin)
            self.assertLess(radius - edge, margin + 1)
            self.assertGreater(board.solid.volume(), 0)
        self.assertEqual(radius, 57)
        # Other footprints can set the radius if the roll flange changes.
        wider = replace(l, arm=variant(bolt_circle=0.12))
        self.assertEqual(frame.nose_radius(wider), 64)

    def test_deliverables(self):
        with tempfile.TemporaryDirectory() as tmp:
            mix = [25, 20, 22.5, 25, 25, 20, 20, 25]
            pack = generate(ARM, Path(tmp), mix)
            with ZipFile(pack) as archive:
                self.assertIsNone(archive.testzip())
                self.assertFalse(
                    {"cover.stl", "closed.glb"}.intersection(archive.namelist())
                )
                self.assertIn("bank.md", archive.namelist())
                self.assertIn("test-retainer.stl", archive.namelist())
            folder = pack.parent
            with (folder / "channels.csv").open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual([float(row["pitch_mm"]) for row in rows], mix)
            paths = list(folder.glob("*.stl"))
            self.assertEqual(len(paths), 9 + len(set(mix)))
            for path in paths:
                mesh = trimesh.load(path)
                self.assertTrue(mesh.is_volume, path.name)
                self.assertEqual(mesh.body_count, 1)
            scene = trimesh.load_scene(folder / "open.glb")
            np.testing.assert_allclose(scene.extents[:2], [0.185, 0.185], atol=1e-6)
            plate = scene.geometry["Nose"].vertices
            np.testing.assert_allclose(
                np.ptp(plate[np.isclose(plate[:, 2], 0), :2], axis=0),
                [0.114, 0.114],
                atol=1e-6,
            )
            service = trimesh.load_scene(folder / "service.glb")
            self.assertNotIn("Cable_space", service.geometry)
            for key, lift in [
                ("Board", 0.03),
                ("01 Hall", 0.03),
                ("08 Hall", 0.03),
                ("Retainer", 0),
            ]:
                self.assertAlmostEqual(
                    service.graph[key][0][2, 3] - scene.graph[key][0][2, 3], lift
                )
            nodes = scene.graph.nodes_geometry
            self.assertEqual(sum(n.endswith("STS3215") for n in nodes), 8)
            self.assertEqual(sum(n.endswith("Hall") for n in nodes), 8)
            for i, d in enumerate(mix, 1):
                for name in ("Winder", "Tendon"):
                    self.assertEqual(
                        scene.graph[f"{i:02} {name}"][1], f"{name} {d:g}mm"
                    )
            self.assertNotIn("Cover", scene.geometry)
            commands = json.loads((folder / "bank.json").read_text())["commands"]
            pattern = next(
                step for step in commands if step["command"] == "solid.pattern.circular"
            )
            self.assertEqual(pattern["params"]["count"], 8)
            self.assertNotIn("Winder", pattern["params"]["bodies"])
            roots = [
                step["params"]["radius"]
                for step in commands
                if step["params"].get("body_name", "").startswith("Winder_")
            ]
            self.assertEqual(roots, [d / 2 - 1 for d in mix])
            self.assertIn("fork axial 2.95", (folder / "fit.md").read_text())
