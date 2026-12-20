import json
import math
import subprocess
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from unittest import mock

from robot.arm import cad, catalog, hubs, parts, sheet, spec

ARM = spec.linkage(spec.load())  # archived linkage regression
EXPECT = {"bodies": 3, "volume_mm3": 1000.0}


def cli_report(bodies: int, volume: float, *, totals=True) -> str:
    """What `solidcraft-cli run` prints: the `measure` JSON, with the
    totals the kernel gives, or per body only."""
    each = volume / bodies
    report: dict = {
        "bodies": [{"name": f"Body{i}", "volume_mm3": each} for i in range(bodies)]
    }
    if totals:
        report["body_count"] = bodies
        report["total"] = {"volume_mm3": volume}
    return json.dumps(report, indent=1) + "\n"


class BuildTest(unittest.TestCase):
    def test_reads_the_measurements_the_cli_prints(self):
        for totals in (True, False):
            found = cad.measured(
                "Built 3 bodies\n" + cli_report(3, 1000.0, totals=totals)
            )
            self.assertEqual(found, EXPECT)
        with self.assertRaises(cad.BuildError):
            cad.measured("nothing measured\n")
        with self.assertRaises(cad.BuildError):
            cad.measured("{not json")

    def test_verify_wants_the_bodies_and_the_volume_within_tolerance(self):
        self.assertEqual(
            cad.verify(EXPECT, {"bodies": 3, "volume_mm3": 1004.0}, 0.005), []
        )
        problems = cad.verify(EXPECT, {"bodies": 2, "volume_mm3": 1006.0}, 0.005)
        self.assertEqual(len(problems), 2)
        self.assertIn("2 bodies, expected 3", problems[0])
        self.assertIn("0.60% off", problems[1])

    def test_build_skips_without_the_cli(self):
        with (
            mock.patch.object(cad.shutil, "which", return_value=None),
            mock.patch.object(cad.subprocess, "run") as run,
        ):
            self.assertIsNone(cad.build(Path("build/arm.json"), EXPECT, 0.005))
        run.assert_not_called()

    def test_build_runs_the_script_and_checks_it(self):
        path = Path("build/arm.json")

        def completed(
            code: int, out: str, err: str = ""
        ) -> subprocess.CompletedProcess:
            return subprocess.CompletedProcess([], code, stdout=out, stderr=err)

        with mock.patch.object(
            cad.shutil, "which", return_value="/usr/bin/solidcraft-cli"
        ):
            with mock.patch.object(
                cad.subprocess, "run", return_value=completed(0, cli_report(3, 1000.2))
            ) as run:
                self.assertEqual(
                    cad.build(path, EXPECT, 0.005), {"bodies": 3, "volume_mm3": 1000.2}
                )
            run.assert_called_once_with(
                ["solidcraft-cli", "run", "build/arm.json"],
                check=False,
                capture_output=True,
                text=True,
            )
            with (
                mock.patch.object(
                    cad.subprocess,
                    "run",
                    return_value=completed(1, "", "step 9 (solid.fillet): no edge"),
                ),
                self.assertRaises(cad.BuildError) as failed,
            ):
                cad.build(path, EXPECT, 0.005)
            self.assertIn("step 9 (solid.fillet)", str(failed.exception))
            with (
                mock.patch.object(
                    cad.subprocess,
                    "run",
                    return_value=completed(0, cli_report(3, 900.0)),
                ),
                self.assertRaises(cad.BuildError) as wrong,
            ):
                cad.build(path, EXPECT, 0.005)
            self.assertIn(
                "build/arm.sc doesn't match build/arm.json", str(wrong.exception)
            )
            self.assertIn("900 mm³, expected 1000", str(wrong.exception))


class CadTest(unittest.TestCase):
    def test_script(self):
        out = cad.script(ARM)
        json.dumps(out)  # a batch file
        commands = [step["command"] for step in out["commands"]]
        self.assertEqual(
            commands.count("component.create"), len(ARM.joints) + 7
        )  # base, opposite jaw, crank, four rods
        # Materials per density: nominal ones plus one per lump with a set mass.
        created = [
            s["params"] for s in out["commands"] if s["command"] == "material.create"
        ]
        names = [m["name"] for m in created]
        self.assertIn("arm aluminium", names)  # the tubes
        self.assertEqual(
            sum(n.startswith("arm motor") for n in names), 4
        )  # GIMs, servos, hand, steppers
        assigned = {
            s["params"]["material"]
            for s in out["commands"]
            if s["command"] == "material.assign"
        }
        self.assertEqual(assigned, set(names))
        bodies, hinges = cad.assembly(ARM)
        self.assertEqual(
            out["expect"]["bodies"],
            sum(map(len, bodies.values())) + 2 + 4 + 26 * ARM.bank.count,
        )
        # The plate and the lime floor cross, 1 m out from the base centre each way.
        floor = [
            s["params"]
            for s in out["commands"]
            if s["params"].get("body_name", "").startswith("base.floor")
        ]
        self.assertEqual(sorted(f["length"] for f in floor), [10.0, 2000.0])
        self.assertTrue(all(f["center"][:2] == [0.0, 0.0] for f in floor))
        # Round solids and bores are each a cylinder step.
        cylinders = sum(
            int(s.shape != "box") + int(s.shape == "tube") + len(s.cross_holes)
            for ss in bodies.values()
            for s in ss
        )
        # Count arm hardware separately from the bank's pattern and angled cuts.
        arm_cylinders = [
            step
            for step in out["commands"]
            if step["command"] == "solid.cylinder"
            and step["params"]["name"].split(".")[0] in bodies
        ]
        self.assertEqual(len(arm_cylinders), cylinders)
        rods = {
            s["params"]["name"]: s["params"]["radius"]
            for s in out["commands"]
            if s["command"] == "solid.cylinder"
        }
        for body in (
            "elbow_flex_rod",
            "elbow_flex_rod2",
            "elbow_flex_rod3",
            "elbow_flex_rod4",
        ):
            self.assertEqual(rods[f"{body}.rod"], 3.96875)
            self.assertEqual(rods[f"{body}.rod bore"], 2.31775)
        # One sketch per sheet, one guide gusset and three M3 nuts.
        sheets = sum(1 for ss in bodies.values() for s in ss if s.sheet)
        self.assertEqual(commands.count("sketch.create"), sheets + 4)
        self.assertEqual(commands.count("solid.extrude"), sheets + 4)
        self.assertEqual(commands.count("sketch.finish"), sheets + 4)
        self.assertEqual(commands.count("joint.as_built"), len(hinges))
        self.assertEqual(commands.count("joint.limits"), len(ARM.joints) + 2)
        crank = next(
            step["params"]
            for step in out["commands"]
            if step["command"] == "joint.limits"
            and step["params"]["joint"] == "elbow_flex_crank"
        )
        self.assertEqual(crank["min"], ARM.drive.crank_min)
        # Limits come after every joint, so the loop closes at the zero pose first.
        self.assertGreater(
            commands.index("joint.limits"),
            max(i for i, c in enumerate(commands) if c == "joint.as_built"),
        )
        self.assertEqual(
            sorted(out["printed"]),
            [
                "Idler",
                "Plunger",
                "Saddle",
                "Servo_clamp",
                "Tube_clamp",
                "jaw.finger",
                "opposite.finger",
            ],
        )

    def test_bank_on_rolling_link(self):
        def params(arm, command):
            return [
                p["params"]
                for p in cad.script(arm)["commands"]
                if p["command"] == command
            ]

        move = next(
            p for p in params(ARM, "solid.move") if p["name"] == "Rear tendon bank"
        )
        self.assertEqual(move["angle"], -90)
        self.assertEqual(move["axis"], [0, 1, 0])
        self.assertEqual(move["translate"], [440, 0, 214.85])
        members = next(
            p["bodies"]
            for p in params(ARM, "component.move_bodies")
            if p["component"] == "forearm"
        )
        refs = move["bodies"]
        self.assertEqual(len(set(refs)), 160)
        self.assertNotIn("Cover", refs)
        self.assertTrue(set(refs) <= set(members))
        for name in (
            "Board",
            "Nose",
            "Saddle",
            "Servo_clamp",
            "Tube_clamp",
            "Plunger (6)",
            "Clamp_band",
            "Cross_pin",
            "Hall (6)",
            "STS3215 (6)",
            "Winder_06",
            "Tendon_06",
        ):
            self.assertIn(name, refs)
        densities = {
            r["name"]: r["density_g_cm3"] for r in params(ARM, "material.create")
        }
        assigned = {
            name: densities[r["material"]]
            for r in params(ARM, "material.assign")
            for name in r["bodies"]
            if name in refs
        }
        self.assertEqual(set(assigned), set(refs))
        from robot.arm.bank.export import instance_name

        mass = sum(
            assigned[instance_name(part.name, station)] * part.solid.volume() / 1e6
            for station, part, _ in ARM.bank_model.instances()
        )
        self.assertAlmostEqual(
            mass, sum(s.mass for s in ARM.bank_model.components), places=7
        )
        bom = cad.bom(ARM)
        self.assertIn("6 STS3215 stations, Ø167 × 127 mm", bom)
        self.assertIn("S.310", bom)
        self.assertNotIn("LC072H07M", bom)
        bare = replace(ARM, bank=replace(ARM.bank, enabled=False))
        self.assertFalse(params(bare, "solid.pattern.circular"))
        self.assertNotIn("rear tendon bank", cad.bom(bare))
        self.assertEqual(
            cad.script(ARM)["expect"]["bodies"] - cad.script(bare)["expect"]["bodies"],
            len(refs),
        )

    def test_clamp_holes_cut_both_tube_walls(self):
        cuts = [
            step["params"]
            for step in cad.script(ARM)["commands"]
            if " clamp hole " in step["params"].get("name", "")
        ]
        self.assertEqual(len(cuts), 6)
        for cut in cuts:
            self.assertEqual(cut["operation"], "cut")
            self.assertEqual(cut["axis"], "Y")
            self.assertEqual(cut["radius"], 1.7)
            self.assertLess(cut["base"][1], -19.05)
            self.assertGreater(cut["base"][1] + cut["height"], 19.05)
        upper = [cut["base"][0] for cut in cuts if cut["targets"] == ["upper_arm.tube"]]
        self.assertCountEqual(upper, [-24, 24, 42, 503, 485, 467])

    def test_sheet_sketch_lands_on_the_part(self):
        out = cad.script(ARM)
        steps = out["commands"]
        i = next(
            k
            for k, s in enumerate(steps)
            if s["command"] == "sketch.create"
            and s["params"]["name"] == "upper_arm.shoulder_plate+ sketch"
        )
        create = steps[i]["params"]
        self.assertEqual(create["plane"], "XZ")
        self.assertAlmostEqual(
            create["offset"], (ARM.tube.outer / 2 + hubs.layout(ARM).t) * 1000
        )
        circles = []
        for s in steps[i + 1 :]:
            if s["command"] == "solid.extrude":
                self.assertEqual(s["params"]["distance"], 6.35)
                break
            if s["command"] == "sketch.circle.center":
                circles.append(s["params"])
        # A boss screw hole on the Ø25 circle about the lift axis: world
        # (12.5, ·, 124.85) is sketch (12.5, -124.85) on XZ. The last tube bolt is
        # the spring anchor, 42 mm out.
        self.assertIn({"center": [12.5, -124.85], "diameter": 3.4}, circles)
        self.assertIn({"center": [42.0, -124.85], "diameter": 3.4}, circles)
        plate = hubs.plate_sheet(ARM, hubs.layout(ARM))
        self.assertEqual(len(circles), len(plate.holes))

    def test_rounded_outline_endpoints_still_match(self):
        # A micron gap can leave only the holes as extrudable profiles.
        from collections import Counter

        ends = Counter()
        for step in cad.script(ARM)["commands"]:
            command, params = step["command"], step["params"]
            if command == "sketch.line":
                ends.update(map(tuple, params["points"]))
            elif command == "sketch.arc.three_point":
                x, y = params["start"]
                u, v = params["through"]
                a, b = params["end"]
                self.assertGreater(abs((u - x) * (b - y) - (a - x) * (v - y)), 1e-9)
                ends.update(tuple(params[key]) for key in ("start", "end"))
            elif command == "sketch.finish":
                self.assertTrue(all(count == 2 for count in ends.values()), ends)
                ends.clear()

    def test_turret_tops_follow_the_motor_holes(self):
        layout = hubs.layout(ARM)
        side = hubs.side_sheet(ARM, layout)
        radius = layout.side_half
        self.assertAlmostEqual(radius, 0.0527)
        # Independent integration across the straight leg, blends and crown,
        # with the boss opening and all eight mounting holes removed.
        self.assertAlmostEqual(side.area * 1e6, 8509.856, places=3)
        self.assertAlmostEqual(side.centroid[1] * 1000, -14.032, places=3)
        margin = catalog.load().sheets[side.stock].min_edge
        for hole in side.holes:
            if hole.kind == "clearance":
                self.assertAlmostEqual(
                    radius - math.hypot(*hole.at) - hole.diameter / 2, margin
                )
        # Both sketches track the motor circle below the equator, then blend
        # into straight-sided legs without a line between the tangent arcs.
        steps = cad.script(ARM)["commands"]
        for name in ("turret.side+ sketch", "turret.side- sketch"):
            start = next(
                i for i, s in enumerate(steps) if s["params"].get("name") == name
            )
            arcs = []
            for step in steps[start + 1 :]:
                if step["command"] == "sketch.finish":
                    break
                if step["command"] == "sketch.arc.three_point":
                    arcs.append(step["params"])
            self.assertEqual(len(arcs), 6)
            self.assertEqual(arcs[0]["end"][0], 38.0)
            self.assertEqual(arcs[0]["start"], arcs[1]["start"])
            self.assertEqual(arcs[-1]["start"][0], -38.0)
            self.assertEqual(arcs[-1]["end"], arcs[-2]["end"])
            for arc in arcs[1:-1]:
                for point in arc.values():
                    self.assertAlmostEqual(
                        math.dist(point, (0, -124.85)), 52.7, delta=0.001
                    )

    def test_flat_turret_folds_onto_the_motor_axes(self):
        layout = hubs.layout(ARM)
        flat = hubs.turret_flat(ARM, layout)
        side = hubs.side_sheet(ARM, layout)
        base = hubs.base_sheet(ARM, layout)
        length, radius = flat.bounds[1]
        self.assertEqual(base.bounds[1][0], 0.038)
        for start, end in flat.bends:
            self.assertAlmostEqual(math.dist(start, end), 0.076)
        dxf = sheet.dxf(flat)
        self.assertEqual(dxf.count("\nARC\n"), 12)
        self.assertEqual(dxf.count("\n40\n6.0000\n"), 4)
        self.assertEqual(dxf.count("\n40\n52.7000\n"), 8)
        bosses = [hole.at for hole in flat.holes if hole.kind == "plain"]
        self.assertEqual(bosses, [(radius, 0.0), (length - radius, 0.0)])
        for hole in flat.holes:
            if hole.note == "GIM housing":
                self.assertAlmostEqual(
                    min(math.dist(hole.at, p) for p in bosses), 0.046
                )

        # The DXF marks one line per bend, in the middle of its allowance.
        ((left, _), _), ((right, _), _) = flat.bends
        t = flat.thickness
        allowance = math.pi / 2 * t * (1 + catalog.load().sheets[flat.stock].k_factor)
        for end in (left, length - right):
            height = end - radius - allowance / 2 + t
            self.assertAlmostEqual(height, -side.bounds[0][1])
        outside = right - left - allowance + 4 * t
        self.assertAlmostEqual(outside, base.bounds[1][1] - base.bounds[0][1])

    def test_running_the_script_saves_a_design_and_prints_beside_it(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "build" / "arm.json"
            cad.write(ARM, path)
            commands = json.loads(path.read_text())["commands"]
            # The export can't make the folder its STLs go in, so the writer does.
            self.assertTrue((path.parent / "prints").is_dir())
        last = commands[-1]
        self.assertEqual(last["command"], "file.save_as")
        self.assertEqual(last["params"]["path"], str(path.resolve().with_suffix(".sc")))
        stls = [
            c["params"]["path"] for c in commands if c["command"] == "file.export_stl"
        ]
        self.assertEqual(len(stls), 7)
        self.assertTrue(
            all(s.startswith(str(path.resolve().parent / "prints")) for s in stls)
        )

    def test_extruded_profile_masses_match_simulation(self):
        steps = cad.script(ARM)["commands"]
        densities = {
            s["params"]["name"]: s["params"]["density_g_cm3"]
            for s in steps
            if s["command"] == "material.create"
        }
        assigned = {
            name: densities[s["params"]["material"]]
            for s in steps
            if s["command"] == "material.assign"
            for name in s["params"]["bodies"]
        }
        bodies, _ = parts.assembly(ARM, closed=True, mounted=True)
        for component, solids in bodies.items():
            for solid in solids:
                if solid.sheet:
                    part = solid.sheet.sheet
                    name = f"{component}.{solid.name}"
                    volume = part.area * part.thickness
                    mass = assigned[name] * 1000 * volume
                    # CAD densities round to 0.0001 g/cm³, including the
                    # effective densities of the hand and both fingers.
                    self.assertAlmostEqual(
                        mass, solid.mass, delta=0.05 * volume, msg=name
                    )

    def test_sheets_and_bom(self):
        with tempfile.TemporaryDirectory() as tmp:
            old = Path(tmp) / "pan_dog.dxf"
            other = Path(tmp) / "custom.dxf"
            old.write_text("previous cut")
            other.write_text("other cut")
            written = cad.write_sheets(ARM, Path(tmp))
            self.assertFalse(old.exists())
            self.assertEqual(
                old.with_suffix(".dxf.retired").read_text(), "previous cut"
            )
            self.assertTrue(other.exists())
            names = sorted(p.stem for p in written)
            self.assertIn("shoulder_plate", names)
            self.assertIn("HOLD_forearm_plate", names)
            self.assertNotIn("lift_ear", names)
            self.assertNotIn("ear_disc", names)
            self.assertNotIn("tube_jig", names)
            self.assertIn("shoulder_jig", names)
            self.assertIn("elbow_jig", names)
            self.assertIn("turret_u", names)
            strap = (Path(tmp) / "shoulder_strap.dxf").read_text()
            self.assertEqual(strap.count("\nCIRCLE\n8\nTAP\n"), 3)
            self.assertEqual(strap.count("\n40\n1.2500\n"), 3)
            text = (Path(tmp) / "fork_ear.dxf").read_text()
            tapped = (Path(tmp) / "fork_ear_tapped.dxf").read_text()
            for ear, count in ((text, 0), (tapped, 4)):
                self.assertEqual(ear.count("\nCIRCLE\n8\nTAP\n"), count)
                self.assertEqual(ear.count("\n40\n3.3000\n"), 2)
                self.assertEqual(ear.count("\n40\n1.7000\n"), 4 - count)
                # Two tab slots and two adjustment slots in addition to the perimeter.
                profile = parts.sheets(ARM)["fork_ear"][1]
                edges = sum(seg[0] == "line" for seg in profile.segments())
                self.assertEqual(ear.count("\nLINE\n8\nOUTLINE\n"), edges + 16)
            self.assertIn("\nREAM\n", text)  # the 688 seat
        bom = cad.bom(ARM)
        self.assertIn(
            "| rod 5/16 in OD × 0.065 in wall 6061-T6 tube, 488 mm, "
            "drill both ends to 5 mm then tap M6 × 1 (one RH, one LH) | 4 |",
            bom,
        )
        self.assertIn("forearm tube, 586.6 mm", bom)
        self.assertIn("upper_arm tube, 557 mm", bom)
        self.assertNotIn("fork stops", bom)
        self.assertNotIn("blade", bom)
        self.assertIn("| elbow_ear | 2 |", bom)
        self.assertIn("| fork_ear_tapped | 1 |", bom)
        self.assertIn("Turn two Ø7.6 × 0.9 grooves", bom)
        self.assertIn("70 mm overall", bom)
        self.assertIn("| shoulder_plate | 1 |", bom)
        self.assertIn("counterbore Ø6 × 1.5", bom)
        self.assertIn("HOLD forearm roll", bom)
        self.assertIn("| lift_strap | 1 |", bom)
        self.assertIn("| shoulder_strap | 1 |", bom)
        self.assertIn("| journal_disc | 4 |", bom)
        self.assertIn("| journal_disc_al6061_4mm | 1 |", bom)
        self.assertIn("| journal_disc_al6061_0p8mm | 1 |", bom)
        self.assertIn("| crank_disc | 1 |", bom)
        self.assertIn("| crank_disc_al6061_0p8mm | 1 |", bom)
        self.assertIn("| bolt m6_csk x 0.012 | 6 | 6 crank bridge, flush |", bom)
        self.assertIn("countersink the outer face", bom)
        self.assertNotIn("under heads", bom)
        self.assertNotIn("94669A311", bom)
        self.assertIn("35.444 mm chord (0.044 mm gap)", bom)
        self.assertIn("| Tube clamps | 6 | 35.7 | 35.4 |", bom)
        self.assertIn("| Elbow core | 4 | 54.3 | 54 |", bom)
        self.assertIn("| Fork ties, drill Ø6.2 mm | 2 | 54.3 | 54 |", bom)
        self.assertIn(
            "fork A HOLD, smooth through 95.2 mm, full thread by 98.7 mm", bom
        )
        self.assertIn(
            "fork B HOLD, smooth through 140.7 mm, full thread by 146.7 mm", bom
        )
        self.assertNotIn("shoulder s6 x 0.040", bom)
        self.assertIn("cut_jig.stl", bom)
        self.assertNotIn("shim m3_", bom)
        self.assertIn("| bolt m3 x 0.055 | 9 | 3 upper_arm shoulder", bom)
        self.assertIn("| bolt m3 x 0.065 | 4 | 4 fork core", bom)
        self.assertIn("standoff m6 x 0.100 | 3 | 3 crank bridge, trim to 97 mm", bom)
        self.assertIn("| 6 | 6.3 | 2 | 2 fork B outer", bom)
        self.assertIn("| 25 | 25.3 | 2 | 2 fork B plate", bom)
        self.assertNotIn("spacer m6 x", bom)
        self.assertNotIn("barrel", bom)
        self.assertIn("4.2 mm nominal penetration and 2.15 mm tip recess", bom)
        self.assertIn("| bearing 688 |", bom)
        for hand in ("RH", "LH"):
            self.assertIn(f"| POS6 male steel M6 × 1 {hand} | 4 |", bom)
            self.assertIn(f"| M6 × 1 thin jam nut {hand} | 4 |", bom)
        self.assertNotIn("Hyper Hub", bom)
        self.assertNotIn("roll_plug", bom)
        self.assertIn(
            "| bearing 6708 | 3 | 2 roll plates HOLD, 1 crank ring on the lift hub's journal |",
            bom,
        )
        self.assertNotIn("6808", bom)
        self.assertIn("| bearing 688 | 4 |", bom)
        self.assertNotIn("626", bom)
        self.assertNotIn("TBD", bom.split("| M3 low head TBD")[0])
        self.assertIn("annular 50T pulley", bom)

    def test_joints_sit_at_the_zero_pose(self):
        joints = [
            s["params"]
            for s in cad.script(ARM)["commands"]
            if s["command"] == "joint.as_built"
        ]
        self.assertEqual(joints[1]["at"]["point"], [0.0, 0.0, 124.85])
        self.assertEqual(joints[2]["at"]["point"], [530.0, 0.0, 124.85])
        self.assertEqual(joints[4]["at"]["point"], [1053.0, 0.0, 214.85])
        # The crank turns at the centre of the common lift axis.
        crank = next(j for j in joints if j["name"] == "elbow_flex_crank")
        self.assertEqual(crank["at"]["point"][0], 0.0)
        self.assertEqual(crank["at"]["point"][1], 0.0)
