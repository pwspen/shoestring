import csv
import itertools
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
from robot.arm.bank import base, check, fit, frame, inertia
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
        self.assertAlmostEqual(l.rail_ends[1] - l.rail_ends[0], 94.8)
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
        plate, guide, pcb, collar, band = frame.frame(l)
        self.assertEqual(collar.solid.min_gap(band.solid, 1), 0)
        self.assertLess(pcb.solid.bounding_box()[5], 0)
        self.assertEqual(guide.name, "Guide_frame")
        self.assertEqual(plate.solid.min_gap(guide.solid, 1), 0)
        self.assertEqual(plate.solid.min_gap(collar.solid, 1), 0)

    def test_plate_is_through_cut_and_frame_is_one_print(self):
        l = self.selected.layout
        plate, guide, pcb, *_ = frame.frame(l)
        sheet = base.plate(l)
        self.assertAlmostEqual(
            plate.solid.volume() * 1e-9, sheet.area * sheet.thickness, delta=3e-8
        )
        self.assertEqual(len(sheet.holes), 1 + 3 * l.bank.count)
        self.assertEqual(len(plate.steps), 1 + len(sheet.holes))
        for step, hole in zip(plate.steps[1:], sheet.holes, strict=True):
            self.assertEqual(step["command"], "solid.cylinder")
            cut = step["params"]
            self.assertEqual(cut["operation"], "cut")
            np.testing.assert_allclose(cut["base"][:2], np.multiply(hole.at, 1000))
            self.assertAlmostEqual(cut["radius"], hole.diameter * 500)
            self.assertLess(cut["base"][2], 0)
            self.assertGreater(cut["base"][2] + cut["height"], l.plate_top)
        self.assertEqual(len(guide.solid.decompose()), 1)
        self.assertAlmostEqual(guide.solid.min_gap(pcb.solid, 1), 0)
        self.assertGreaterEqual(check.access(l, frame.frame(l)), 1)
        oversized = replace(
            l,
            arm=replace(
                l.arm, bank=replace(l.bank, mount=replace(l.bank.mount, nut_tool=0.02))
            ),
        )
        with self.assertRaisesRegex(spec.SpecError, "fastener access"):
            check.access(oversized, frame.frame(l))

    def test_single_rail_needs_neither_gauge_nor_board(self):
        l = self.selected.layout
        plate, guide, pcb, *_ = frame.frame(l)
        for travel in (0, 10, 20):
            bodies = {part.name: part.solid for part in cartridge(l, travel, 0)}
            for lower, upper in (
                ("Rail_spacer", "Rail_nut"),
                ("Rail_spacer", "Rail_stop"),
                ("Rail", "Rail_stop"),
                ("Rail_nut", "Rail_tie"),
            ):
                self.assertAlmostEqual(
                    bodies[lower].min_gap(bodies[upper], 1), 0, places=5
                )
            self.assertAlmostEqual(plate.solid.min_gap(bodies["Rail"], 1), 0, places=5)
            self.assertNotIn("Post_guide", bodies)
            self.assertNotIn("Cable_space", bodies)
            self.assertAlmostEqual(guide.solid.min_gap(bodies["Spring_seat"], 1), 0)
            self.assertGreater(bodies["Rail"].min_gap(guide.solid, 1), 0.03)
            bodies["socket"] = guide.solid
            for stop, distance, direction in (
                ("Rail_stop", travel, 1),
                ("socket", l.stroke - travel, -1),
            ):
                moved = bodies["Slide"].translate((0, 0, distance * direction))
                self.assertAlmostEqual(moved.min_gap(bodies[stop], 1), 0)
                self.assertLess((moved ^ bodies[stop]).volume(), 1e-6)
                self.assertGreater(
                    (moved.translate((0, 0, 0.1 * direction)) ^ bodies[stop]).volume(),
                    1,
                )
            self.assertGreater(bodies["Slide"].min_gap(plate.solid, 1), 0.24)
            self.assertGreater(bodies["Slide"].min_gap(pcb.solid, 1), 0.5)
            self.assertAlmostEqual(
                np.mean(bodies["Magnet"].bounding_box()[2::3]), l.hall_z + 10 - travel
            )
            if travel == 10:
                self.assertAlmostEqual(
                    np.mean(bodies["Hall"].bounding_box()[2::3]), l.hall_z
                )
        self.assertGreaterEqual(
            bodies["Rail_tie"].bounding_box()[5] - bodies["Rail_nut"].bounding_box()[5],
            1.4,
        )
        self.assertNotIn("Board_spacer", bodies)

    def test_parallel_fit_pack(self):
        from robot.arm.bank.parallel import board, seat_gap

        l = self.selected.layout
        self.assertGreaterEqual(seat_gap(l), 1)
        self.assertLess(seat_gap(replace(l, takeoff=l.takeoff - 1)), 1)
        with tempfile.TemporaryDirectory() as tmp:
            archive = generate(ARM, Path(tmp))
            with ZipFile(archive) as files:
                commands = json.loads(files.read("bank.json"))["commands"]
                assigned = {
                    name: command["params"]["material"]
                    for command in commands
                    if command["command"] == "material.assign"
                    for name in command["params"]["bodies"]
                }
                self.assertIn("laser-cut aluminium", assigned["Nose"])
                for name in ("Guide_frame", "Tube_clamp"):
                    self.assertIn("printed PETG", assigned[name])
                self.assertIn("steel washer", assigned["Rail_stop"])
                dxf = files.read("board.dxf")
                self.assertEqual(dxf.count(b"CIRCLE"), 1 + len(board(l).holes))
                self.assertEqual(len(board(l).holes), 1 + 2 * l.bank.count)
                for removed in (
                    "alignment-ring.stl",
                    "post-guide.stl",
                    "flange-fit.stl",
                    "without-ring.glb",
                    "spring-seat.stl",
                    "rail-stop.stl",
                    "board-spacer.stl",
                    "nose.stl",
                ):
                    self.assertNotIn(removed, files.namelist())
                for name in ("guide-frame.stl", "tube-clamp.stl", "test-guide.stl"):
                    self.assertIn(name, files.namelist())
                from robot.arm.sheet import dxf as sheet_dxf

                self.assertEqual(
                    files.read("nose.dxf").decode(), sheet_dxf(base.plate(l))
                )
                report = files.read("fit.md").decode()
                self.assertIn("Ø167 × 135", report)
                self.assertIn("individually tied rails", report)
                self.assertNotIn("test-retainer.stl", files.namelist())
                running = trimesh.load_scene(archive.parent / "open.glb")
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
                        {"Rail", "Spring", "Slide", "Nose", "Magnet", "Hall"}
                        <= section.geometry.keys()
                    )
                    self.assertNotIn("Alignment_ring", section.geometry)

    def test_parallel_load_projection(self):
        l = self.selected.layout.channel(0)
        row = calibration(l)
        self.assertAlmostEqual(row["relaxed_start_seat_flex_mm"], 0.092, places=3)
        self.assertAlmostEqual(row["relaxed_start_base_flex_mm"], 0.379, places=3)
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
        self.assertAlmostEqual(gaps["bank to fork axial"], 2.200, places=3)
        self.assertGreater(gaps["rod to bank"], 3.8)
        pack = clearance.RearPack.configured(ARM)
        cylinder = replace(pack, taper=None)
        self.assertAlmostEqual(
            clearance.sweep(ARM, pack=cylinder)["rod to bank"], 1.28, places=2
        )
        self.assertAlmostEqual(gaps["rod to bank"], 4.97, places=2)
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
        _, nose, pcb, *_ = frame.frame(l)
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
            corner, size = l.tongue(tip, tip + 42)
            guide = l.place(fit.box(*corner, *size))
            self.assertAlmostEqual(
                (guide - slide).volume(),
                (pieces["Magnet"].volume() * (4.1 / 4) ** 2),
                places=3,
            )
            magnet = (np.array(pieces["Magnet"].bounding_box()).reshape(2, 3)).mean(
                axis=0
            )
            bounds = np.array(case.bounding_box()).reshape(2, 3)
            self.assertTrue(
                np.all((bounds[0, :2] < magnet[:2]) & (magnet[:2] < bounds[1, :2]))
            )
            self.assertLess(magnet[2], bounds[0, 2])
            for side in (-1, 1):
                self.assertLess(
                    (nose.solid ^ guide.translate((0, side * 0.2, 0))).volume(), 1e-5
                )
                displaced = guide.translate((0, side * 0.4, 0))
                self.assertGreater((nose.solid ^ displaced).volume(), 0.01)
                self.assertLess((pcb.solid ^ displaced).volume(), 1e-5)
                self.assertLess(
                    (nose.solid ^ guide.translate((side * 0.6, 0, 0))).volume(), 1e-5
                )

    def test_clear_bore_and_external_fasteners(self):
        self.assertAlmostEqual(check.passage(ARM), 0.5866)
        with self.assertRaisesRegex(spec.SpecError, "obstructs"):
            check.passage(ARM, 0.035)
        tube, *rotor = parts.primitives(parts.solids(ARM, ARM.links["forearm"]))
        bolts = [
            s for s in rotor if s.name.startswith("yoke_") and s.name.endswith("_bolt")
        ]
        self.assertEqual(len(bolts), 3)
        for bolt in bolts:
            self.assertGreater(abs(bolt.at[2]) - bolt.size[0], tube.size[0])
        self.assertFalse(tube.cross_holes)
        self.assertTrue(all(s.name != "socket_shaft" for s in rotor))

    def test_asymmetric_base_screen(self):
        trials = list(base.comparison(self.selected.layout))
        gap = ARM.bank.guide_gap * 1000
        self.assertGreater(len(trials), 1)
        self.assertEqual(
            min((t for t in trials if t[4] < gap), key=lambda t: t[2])[0],
            ARM.bank.mount.sheet,
        )
        for thin, thick in itertools.pairwise(trials):
            self.assertLess(thin[2], thick[2])
            self.assertGreater(thin[4], thick[4])
        nose = next(p for p in ARM.bank_model.components if p.name == "Bank Nose")
        self.assertAlmostEqual(nose.mass * 1000, trials[-1][2], delta=0.1)

    def test_load_path_and_alternate_position(self):
        model = ARM.bank_model
        l = model.layout
        shoulder = ARM.links["elbow_hub"].end
        bodies, _ = parts.assembly(ARM, closed=True, mounted=True)
        mount = (
            model.fixed[0]
            .solid.rotate((0, -90, 0))
            .scale(0.001)
            .translate((-l.bank.setback, 0, 0))
        )
        tube = mesh._solid(bodies["forearm"][0])
        self.assertLess(mount.min_gap(tube, 0.01), 1e-8)
        for s in parts.primitives(bodies["forearm"]):
            self.assertLess((mesh._solid(s) ^ mount).volume(), 1e-12, s.name)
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
        self.assertAlmostEqual(result.mass, 0.863, delta=0.005)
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
        np.testing.assert_allclose(bank.center, [-0.124467, 0, 0], atol=1e-6)
        np.testing.assert_allclose(
            bank.tensor, np.diag([0.00186762, 0.00151503, 0.00151507]), atol=1e-7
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
            self.assertAlmostEqual(l.point(l.stalk, l.tip_v, l.magnet(10))[2], -3.5)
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
