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

from robot.arm import clearance, mesh, metrics, parts, spec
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

    def test_stock_spring_working_range(self):
        l = self.selected.layout
        s = l.spring
        self.assertEqual(s.part, "LC072H07M")
        self.assertAlmostEqual(l.relaxed - l.stroke - s.solid * 1000, 4.95)
        self.assertGreater((s.outer - 2 * s.wire) * 1000 - l.rail_diameter, 3.6)
        self.assertAlmostEqual(s.rate * l.bank.preload_travel, 9.106)
        self.assertAlmostEqual(
            s.rate * (l.bank.preload_travel + l.bank.stroke), 100.166
        )

    def test_common_ring(self):
        l = self.selected.layout
        self.assertFalse(l.forward)
        self.assertAlmostEqual(
            fit.limits(l)["motor"].bounding_box()[3], l.face + l.body[2]
        )
        self.assertGreaterEqual(self.selected.gap, 1)
        self.assertTrue(l.parallel)
        self.assertEqual(self.selected.roll, -90)
        self.assertEqual(l.angle, 0)
        self.assertEqual(l.rail_ends[1] - l.rail_ends[0], 97.5)
        legacy, trials = fit.solve(variant(parallel_counts=()))
        self.assertEqual({t.roll for t in trials}, {0, 90, -90})
        for t in trials:
            if t.roll or t.layout.angle < legacy.layout.angle:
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
        plate, gauge, pcb = frame.frame(l)
        self.assertEqual(plate.steps[0]["params"]["radius"], 65)
        self.assertLess(pcb.solid.bounding_box()[5], 0)
        self.assertLess(gauge.solid.volume(), 0.25 * math.pi * l.retainer_radius**2 * 3)

    def test_single_rail_needs_neither_gauge_nor_board(self):
        l = self.selected.layout
        plate, gauge, pcb = frame.frame(l)
        for travel in (0, 10, 20):
            bodies = {part.name: part.solid for part in cartridge(l, travel, 0)}
            for lower, upper in (
                ("Spring_seat", "Rail"),
                ("Rail", "Rail_stop"),
                ("Rail_stop", "Rail_tie"),
            ):
                self.assertAlmostEqual(
                    bodies[lower].min_gap(bodies[upper], 1), 0, places=5
                )
            self.assertAlmostEqual(
                plate.solid.min_gap(bodies["Spring_seat"], 1), 0, places=5
            )
            self.assertAlmostEqual(
                plate.solid.min_gap(bodies["Post_guide"], 1), 0, places=5
            )
            # The stepped arm passes beside the stops, so check the sleeve
            # faces in the direction of travel, not the shortest 3D distance.
            for stop, distance, direction in (
                ("Rail_stop", travel, 1),
                ("Spring_seat", l.stroke - travel, -1),
            ):
                moved = bodies["Slide"].translate((0, 0, distance * direction))
                self.assertAlmostEqual(moved.min_gap(bodies[stop], 1), 0)
                self.assertLess((moved ^ bodies[stop]).volume(), 1e-6)
                self.assertGreater(
                    (moved.translate((0, 0, 0.1 * direction)) ^ bodies[stop]).volume(),
                    1,
                )
            self.assertGreater(bodies["Slide"].min_gap(gauge.solid, 1), 0.5)
            self.assertGreater(bodies["Slide"].min_gap(pcb.solid, 1), 0.5)
            self.assertAlmostEqual(
                np.mean(bodies["Magnet"].bounding_box()[2::3]), l.hall_z + 10 - travel
            )
            if travel == 10:
                self.assertAlmostEqual(
                    np.mean(bodies["Hall"].bounding_box()[2::3]), l.hall_z
                )
        # The nut is replaced by a threaded cap on every tube.
        self.assertNotIn("Rail_nut", bodies)
        self.assertGreater(
            gauge.solid.translate((0, 0, 7)).min_gap(bodies["Rail_stop"], 5), 3
        )

    def test_parallel_fit_pack(self):
        from robot.arm.bank.parallel import plates, seat_gap

        l = self.selected.layout
        self.assertGreaterEqual(seat_gap(l), 1)
        self.assertLess(seat_gap(replace(l, takeoff=l.takeoff - 1)), 1)
        with tempfile.TemporaryDirectory() as tmp:
            archive = generate(ARM, Path(tmp))
            with ZipFile(archive) as files:
                for plate in plates(l):
                    dxf = files.read(plate.name.lower() + ".dxf")
                    self.assertEqual(dxf.count(b"CIRCLE"), 1 + len(plate.holes))
                for part in (
                    "spring-seat",
                    "rail-stop",
                    "board-spacer",
                    "post-guide",
                    "alignment-ring",
                ):
                    self.assertIn(part + ".stl", files.namelist())
                report = files.read("fit.md").decode()
                self.assertIn("Ø167 × 140", report)
                self.assertIn("optional alignment ring", report)
                self.assertNotIn("test-retainer.stl", files.namelist())
                running = trimesh.load_scene(archive.parent / "without-ring.glb")
                self.assertNotIn("Alignment_ring", running.geometry)
                self.assertEqual(
                    sum(n.endswith("Rail_stop") for n in running.graph.nodes_geometry),
                    6,
                )
                service = trimesh.load_scene(archive.parent / "service.glb")
                for name in ("Board", "01 Hall"):
                    self.assertAlmostEqual(
                        service.graph[name][0][2, 3] - running.graph[name][0][2, 3],
                        -0.030,
                    )
                for state in ("relaxed", "loaded"):
                    section = trimesh.load_scene(
                        archive.parent / f"section-{state}.glb"
                    )
                    self.assertTrue(
                        {"Rail", "Spring", "Slide", "Post_guide", "Magnet", "Hall"}
                        <= section.geometry.keys()
                    )
                    self.assertNotIn("Alignment_ring", section.geometry)

    def test_parallel_load_projection(self):
        l = self.selected.layout.channel(0)
        row = calibration(l)
        self.assertAlmostEqual(row["relaxed_start_seat_flex_mm"], 0.092, places=3)
        self.assertAlmostEqual(row["relaxed_start_base_flex_mm"], 0.356, places=3)
        for travel, state in ((0, "relaxed"), (l.stroke, "loaded")):
            start, touch, *_ = l.path(travel, 0)
            line = np.subtract(start, touch)
            axial = row[state + "_start_axial_fraction"]
            self.assertAlmostEqual(axial, line[2] / np.linalg.norm(line))
            self.assertAlmostEqual(
                math.hypot(60 * axial, row[state + "_start_side_at_60N"]), 60
            )
            self.assertLess(row[state + "_start_moment_at_60N_Nm"], 1.61)
        self.assertLess(
            row["loaded_start_axial_fraction"], row["relaxed_start_axial_fraction"]
        )
        self.assertAlmostEqual(row["loaded_start_side_at_60N"], 27.82, places=2)
        self.assertAlmostEqual(row["loaded_middle_fleet_deg"], 0)

    def test_round_window_fits_at_rest_but_blocks_removal(self):
        l = variant(parallel_counts=()).bank_model.layout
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

    def test_return_axle_runs_across_arm_and_hand_still_limits_fold(self):
        upper = ARM.links["upper_arm"]
        short = replace(
            upper,
            end=(0.510, 0, 0),
            cut=0.537,
            hubs=(upper.hubs[0], replace(upper.hubs[1], x=0.510)),
        )
        original = replace(ARM, links=ARM.links | {"upper_arm": short})
        self.assertGreater(clearance.roll_balance_gaps(original)["bank return_axle"], 3)
        self.assertGreater(
            clearance.roll_balance_gaps(ARM, step=0.5)["bank return_axle"], 19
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
        self.assertAlmostEqual(gaps["bank to fork axial"], 1.700, places=3)
        self.assertGreater(gaps["rod to bank"], 4)
        pack = clearance.RearPack.configured(ARM)
        cylinder = replace(pack, taper=None)
        self.assertLess(clearance.sweep(ARM, pack=cylinder)["rod to bank"], 0)
        bands = list(pack.sections())
        self.assertAlmostEqual(sum(s.length for s in bands), pack.length)
        self.assertLess(bands[0].radius, 0.073)
        self.assertEqual(bands[-1].radius, pack.radius)
        oversized = clearance.RearPack(ARM.bank.setback, ARM.bank.length, 0.115)
        self.assertLess(clearance.sweep(ARM, pack=oversized)["rod to bank"], 0)
        self.assertNotIn("rod to bank", clearance.sweep(variant(enabled=False)))
        self.assertLess(
            clearance.sweep(
                variant(parallel_stack=(0.08, *ARM.bank.parallel_stack[1:]))
            )["bank to fork axial"],
            0,
        )
        self.assertTrue(any("bank" in key for key in clearance.folded_gaps(ARM)))
        self.assertTrue(any("bank" in key for key in clearance.roll_balance_gaps(ARM)))

    def test_pocket_and_torque_key(self):
        l = self.selected.layout
        _, _, pcb = frame.frame(l)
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
                (pieces["Keeper"] ^ case.translate((0.4, 0, 0))).volume(), 1
            )
            # The guide closes first even when the tip retracts from the PCB.
            tip = l.magnet(travel) - l.bank.magnet[1] * 500
            guide = l.place(fit.pin(l.stalk, l.v, tip, 5, 42))
            for side in (-1, 1):
                self.assertLess(
                    (
                        pieces["Post_guide"] ^ guide.translate((side * 0.2, 0, 0))
                    ).volume(),
                    1e-5,
                )
                displaced = guide.translate((side * 0.4, 0, 0))
                self.assertGreater((pieces["Post_guide"] ^ displaced).volume(), 0.01)
                self.assertLess((pcb.solid ^ displaced).volume(), 1e-5)

    def test_load_path_and_alternate_position(self):
        model = ARM.bank_model
        flange = next(p for p in model.fixed if p.name == "Roll_flange")
        l = model.layout
        x, y, _ = l.point(l.u, l.v, 0)
        key = fit.pin(x, y, -6, 2, 7)
        for i in range(l.bank.count):
            self.assertLess(
                (flange.solid ^ key.rotate((0, 0, i * l.step))).volume(), 1e-6
            )
        shoulder = ARM.links["elbow_hub"].end
        bodies, _ = parts.assembly(ARM, closed=True, mounted=True)
        mount = (
            flange.solid.rotate((0, -90, 0))
            .scale(0.001)
            .translate((-l.bank.setback, 0, 0))
        )
        rotor = {
            s.name: mesh._solid(s)
            for s in parts.primitives(bodies["forearm"])
            if s.at[0] < 0
        }
        self.assertLess(mount.min_gap(rotor["socket_hub-1"], 0.01), 1e-8)
        for name, part in rotor.items():
            self.assertLess((mount ^ part).volume(), 1e-12, name)
        # The flange and stem are circular, so a cylinder screen works at every roll.
        self.assertGreater(
            clearance.RearPack.configured(ARM).fork_gap(ARM)
            - l.front_limit
            - ARM.bank.flange * 1000,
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
        low = nose.translate((-l.bank.setback, 0, -shoulder[2])).rotate((0, 45, 0))
        self.assertGreater(
            (tube ^ low.translate(ARM.links["upper_arm"].end)).volume(), 1e-7
        )
        result = inertia.estimate(model)
        self.assertAlmostEqual(result.mass, 1.307, delta=0.005)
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

    def test_forearm_carries_bank_once(self):
        loaded = metrics.Assembly(ARM)
        bare = metrics.Assembly(variant(enabled=False))
        bank = inertia.estimate(ARM.bank_model)
        np.testing.assert_allclose(bank.center, [-0.127645, 0, 0], atol=1e-6)
        np.testing.assert_allclose(
            bank.tensor, np.diag([0.00295255, 0.00389415, 0.00389415]), atol=1e-7
        )
        for field in ("moving", "total", "swing", "distal"):
            self.assertAlmostEqual(
                getattr(loaded, field) - getattr(bare, field), bank.mass
            )
        for lift, fold in ((18, 18), (90, 90), (90, 150)):
            delta = (
                loaded.pose(lift, fold).diagonal() - bare.pose(lift, fold).diagonal()
            )
            np.testing.assert_allclose(delta, bank.added(ARM, lift, fold), atol=1e-9)
        # The bank sits behind the elbow but above its axis.
        demand = np.array(parts.gravity_moments(ARM, mounted=True))
        original = parts.gravity_moments(bare.arm, mounted=True)
        offsets = np.array(
            [
                ARM.links["upper_arm"].length,
                bank.center[0],
                ARM.links["elbow_hub"].end[2],
            ]
        )
        np.testing.assert_allclose(
            demand - original, 9.81 * bank.mass * offsets, atol=1e-9
        )

    def test_seven_count(self):
        t, _ = fit.solve(variant(pitches=(0.0215,) * 7))
        l = t.layout
        self.assertAlmostEqual(l.step * 7, 360)
        self.assertGreater(l.angle, 0)
        self.assertLess(l.bank.diameter, ARM.bank.diameter)
        self.assertGreaterEqual(t.gap, 1)
        self.assertGreater(check.removal(l, frame.frame(l)), 0.7)

    def test_contacts_and_calibration(self):
        base = self.selected.layout
        for pitch in (0.020, 0.0225, 0.025):
            l = replace(base, pitch=pitch)
            self.assertAlmostEqual(l.turns * math.tau * l.radius, 170)
            self.assertAlmostEqual(l.walk, l.turns * 2.3)
            self.assertAlmostEqual(l.point(l.stalk, l.v, l.magnet(10))[2], -3.5)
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
                    self.assertLess(abs(fleet), 2.80)
                    self.assertAlmostEqual(approach, -fleet)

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
            self.assertIn("fork axial 4.20", (folder / "fit.md").read_text())
