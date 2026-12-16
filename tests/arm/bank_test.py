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

from robot.arm import clearance, mesh, parts, spec
from robot.arm.bank import check, fit, frame, inertia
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
        self.assertAlmostEqual(
            fit.limits(l)["motor"].bounding_box()[3], l.face + l.body[2]
        )
        self.assertGreaterEqual(self.selected.gap, 1)
        self.assertEqual({t.roll for t in self.trials}, {0, 90, -90})
        for t in self.trials:
            if t.roll or t.layout.angle < l.angle:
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
        for mix in (ARM.bank.pitches[::-1], (0.020,) * 6):
            result, _ = fit.solve(variant(pitches=mix))
            self.assertEqual(result.margins, self.selected.margins)
            for i, pitch in enumerate(mix):
                channel = result.layout.channel(i)
                self.assertEqual(pitch, channel.pitch)
                self.assertEqual(shared(channel), expected)
        self.assertGreater(check.removal(l, frame.frame(l)), 0.6)
        # Six sets of angled seats and sockets.
        self.assertAlmostEqual(frame.frame(l)[0].solid.volume(), 59180, delta=100)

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

    def test_compact_fork_needs_the_longer_upper_link_and_fold_limit(self):
        upper = ARM.links["upper_arm"]
        short = replace(
            upper,
            end=(0.510, 0, 0),
            cut=0.537,
            hubs=(upper.hubs[0], replace(upper.hubs[1], x=0.510)),
        )
        original = replace(ARM, links=ARM.links | {"upper_arm": short})
        self.assertLess(clearance.roll_balance_gaps(original)["bank return_axle"], 0)
        self.assertGreater(
            clearance.roll_balance_gaps(ARM, step=0.5)["bank return_axle"], 4
        )
        parallel = replace(
            ARM,
            joints=tuple(
                replace(j, range=(16, 180)) if j.drive else j for j in ARM.joints
            ),
        )
        self.assertLess(clearance.folded_gaps(parallel)["hand to pan"], 0)
        self.assertGreater(clearance.folded_gaps(ARM)["hand to pan"], 5)

    def test_arm_clearances_use_the_configured_bank(self):
        gaps = clearance.sweep(ARM)
        self.assertAlmostEqual(gaps["bank to fork axial"], 7.991, places=3)
        self.assertGreater(gaps["rod to bank"], 8)
        pack = clearance.RearPack.configured(ARM)
        cylinder = replace(pack, taper=None)
        self.assertLess(clearance.sweep(ARM, pack=cylinder)["rod to bank"], 0)
        bands = list(pack.sections())
        self.assertAlmostEqual(sum(s.length for s in bands), pack.length)
        self.assertLess(bands[0].radius, 0.065)
        self.assertEqual(bands[-1].radius, pack.radius)
        oversized = clearance.RearPack(ARM.bank.setback, ARM.bank.length, 0.115)
        self.assertLess(clearance.sweep(ARM, pack=oversized)["rod to bank"], 0)
        self.assertNotIn("rod to bank", clearance.sweep(variant(enabled=False)))
        self.assertLess(
            clearance.sweep(variant(setback=0.065))["bank to fork axial"], 0
        )
        self.assertTrue(any("bank" in key for key in clearance.folded_gaps(ARM)))
        self.assertTrue(any("bank" in key for key in clearance.roll_balance_gaps(ARM)))

    def test_pocket_and_torque_key(self):
        l = self.selected.layout
        _, ring, pcb = frame.frame(l)
        for travel in (0, l.stroke / 2, l.stroke):
            pieces = {p.name: p.solid for p in cartridge(l, travel, 0)}
            slide = pieces["Slide"]
            case = pieces["STS3215"]
            # Pull toward the line outlet, lift out toward the keeper.
            self.assertLess((slide ^ case).volume(), 1e-6)
            self.assertGreater(
                (slide ^ case.translate((-0.1 * l.s, 0, -0.1 * l.c))).volume(), 1
            )
            self.assertGreater(
                (pieces["Keeper"] ^ case.translate((0, 0.4, 0))).volume(), 1
            )
            # The guide closes first even when the tip retracts from the PCB.
            tip = l.magnet(travel) + l.bank.magnet[1] * 500
            guide = l.place(fit.pin(l.stalk, l.v, tip - 25, 5, 25))
            for side in (-1, 1):
                self.assertLess(
                    (ring.solid ^ guide.translate((0, side * 0.2, 0))).volume(), 1e-5
                )
                displaced = guide.translate((0, side * 0.4, 0))
                self.assertGreater((ring.solid ^ displaced).volume(), 0.01)
                self.assertLess((pcb.solid ^ displaced).volume(), 1e-5)

    def test_load_path_and_alternate_position(self):
        model = ARM.bank_model
        flange = next(p for p in model.fixed if p.name == "Roll_flange")
        shoulder = ARM.links["elbow_hub"].end
        bodies, _ = parts.assembly(ARM, closed=True, mounted=True)
        mount = (
            flange.solid.rotate((0, -90, 0))
            .scale(0.001)
            .translate((-ARM.bank.setback, 0, 0))
        )
        rotor = {s.name: mesh._solid(s) for s in bodies["forearm"] if s.at[0] < 0}
        self.assertLess(mount.min_gap(rotor["socket_hub-1"], 0.01), 1e-8)
        for name, part in rotor.items():
            self.assertLess((mount ^ part).volume(), 1e-12, name)
        # The flange and stem are circular, so a cylinder screen works at every roll.
        self.assertGreater(
            clearance.RearPack.configured(ARM).fork_gap(ARM) - ARM.bank.flange * 1000,
            2.9,
        )
        for s in bodies["elbow_hub"]:
            self.assertLess(
                (mesh._solid(s) ^ mount.translate(shoulder)).volume(), 1e-12, s.name
            )
        lower = replace(clearance.RearPack.configured(ARM), below=True)
        self.assertLess(clearance.sweep(ARM, pack=lower)["bank to upper arm"], 0)
        tube = mesh._solid(next(s for s in bodies["upper_arm"] if s.name == "tube"))
        nose = model.fixed[0].solid.rotate((0, -90, 0)).scale(0.001)
        low = nose.translate((-ARM.bank.setback, 0, -shoulder[2])).rotate((0, 45, 0))
        self.assertGreater(
            (tube ^ low.translate(ARM.links["upper_arm"].end)).volume(), 1e-7
        )
        result = inertia.estimate(model)
        self.assertAlmostEqual(result.mass, 1.218, delta=0.005)
        high = result.added(ARM, 90, 90)
        low = result.added(ARM, 90, 90, below=True)
        self.assertAlmostEqual(high[2], low[2], delta=0.0001)
        self.assertAlmostEqual(
            high[1] - low[1],
            4 * result.mass * ARM.links["upper_arm"].length * shoulder[2],
            delta=0.0001,
        )
        self.assertGreater(
            result.added(ARM, 90, 150, below=True)[0], result.added(ARM, 90, 150)[0]
        )

    def test_seven_count(self):
        t, _ = fit.solve(variant(pitches=(0.0215,) * 7))
        l = t.layout
        self.assertAlmostEqual(l.step * 7, 360)
        self.assertLessEqual(l.angle, self.selected.layout.angle)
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
                    self.assertLess(abs(fleet), 2.78)
                    self.assertLess(abs(approach), 1.13)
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
                self.assertIn("keeper.stl", archive.namelist())
                self.assertIn("flange-fit.stl", archive.namelist())
            folder = pack.parent
            with (folder / "channels.csv").open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual([float(row["pitch_mm"]) for row in rows], mix)
            paths = list(folder.glob("*.stl"))
            self.assertEqual(len(paths), 11 + len(set(mix)))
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
            self.assertIn("fork axial 7.99", (folder / "fit.md").read_text())
