"""External arm uses the same installation in analysis, SolidCraft and Newton."""

import math
import unittest
from dataclasses import replace

import numpy as np

from robot.arm import balance, cad, parts, spec, stops, tripod
from robot.arm.split import (
    bank,
    check,
    drive,
    holding,
    layout,
    passive,
    payload,
    shaft,
    wrist,
)


class SplitTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.load(split=True)

    def test_finished_stock_and_stations(self):
        arm = self.arm
        for assembly in (tripod.assembly(arm), cad.assembly(arm, three_finger=True)):
            bodies, _ = assembly
            for name, span in (("upper_arm", 0.4302), ("forearm", 0.4091)):
                (tube,) = (
                    part
                    for part in bodies["elbow_hub" if name == "forearm" else name]
                    if part.name == "tube"
                )
                self.assertAlmostEqual(tube.size[2], 18 * 0.0254)
                self.assertAlmostEqual(arm.links[name].length, span)
                self.assertAlmostEqual(arm.links[name].hubs[-1].x, span)
        self.assertAlmostEqual(arm.reach, 0.9893)
        self.assertAlmostEqual(spec.load().reach, 1.203)
        radius, width, _ = arm.split.closed_face
        self.assertLess(radius + width / 2, arm.tube.length - arm.bank.setback)

    def test_horizontal_limits(self):
        for i, kg in enumerate(holding.horizontal_limits(self.arm)):
            effort, _ = holding.loads(self.arm, 0, 0, kg)
            rated, _ = parts.torque_limits(self.arm, self.arm.joints[i + 1])
            self.assertAlmostEqual(abs(effort[i]), rated)
            self.assertGreater(kg, 2.2)

    def test_installed_parts(self):
        b, _ = tripod.assembly(self.arm)
        names = {part.name for group in b.values() for part in group}
        self.assertNotIn("elbow_axle", names)
        self.assertEqual(
            {n for n in names if "belt" in n or "idler" in n.lower()},
            set(),
        )
        self.assertFalse(
            any(n.endswith(("_stepper", "_tr8", "_slider")) for n in names)
        )
        for part in (
            "trunnion1",
            "trunnion-1",
            "open_strike",
            "closed_bumper",
            "fork_roll_winch",
            "socket_roll_drum",
            "socket_magnet",
        ):
            self.assertIn(part, names)
        self.assertEqual(sum(n.endswith("_STS3215") for n in names), 6)
        self.assertEqual(len(wrist.feeds(self.arm)), 6)
        self.assertLess(
            sum(s.mass for s in b["elbow_hub"] if s.name.startswith("bank")), 0.60
        )
        self.assertTrue(all(s.volume > 0 for group in b.values() for s in group))
        solids, _ = cad.assembly(self.arm, three_finger=True)
        self.assertTrue(any(p.name.startswith("external_") for p in solids["forearm"]))
        for link, prefix in (
            ("turret", "lift_strand"),
            ("upper_arm", "elbow_strand"),
            ("elbow_hub", "fork_roll_strand"),
            ("forearm", "external_"),
        ):
            materials = {s.material for s in solids[link] if s.name.startswith(prefix)}
            self.assertEqual(materials, {"tendon"}, link)
        self.assertGreater(parts.mass_properties(b["elbow_hub"])[0], 0)

    def test_fork_registration(self):
        arm = self.arm
        bodies, _ = tripod.assembly(arm)
        hub = {p.name: p for p in bodies["elbow_hub"]}
        base = spec.load()
        shift = arm.split.spindle - base.split.spindle - arm.split.bank_shift
        self.assertAlmostEqual(shift, -0.0376)
        self.assertAlmostEqual(arm.bank.setback, base.split.rear - shift)
        self.assertAlmostEqual(
            arm.compact.belt_x, base.compact.belt_x + shift - arm.split.drive_setback
        )
        self.assertAlmostEqual(
            arm.compact.servo_face,
            base.compact.servo_face + shift - arm.split.drive_setback,
        )
        bulkhead = next(p for p in bodies["bank"] if p.name == "bank_carrier")
        plate = bulkhead.geometry.translate(arm.split.height * bank.Z)
        self.assertAlmostEqual(plate.bounding_box()[0], 0.00275 + arm.split.bank_shift)
        for name in ("fork_fork+", "fork_fork-"):
            ear = hub[name]
            profile = ear.sheet.sheet
            self.assertEqual(profile.holes[0].at, (0, 0))
            for hole in profile.holes[1:-6]:
                self.assertAlmostEqual(math.hypot(*hole.at), 0.0125)
            # The unbroken straight crosses roll height on the common normal.
            self.assertTrue(
                any(
                    seg[0] == "line"
                    and seg[1][0] == seg[2][0] == 0
                    and seg[1][1] < arm.split.height < seg[2][1]
                    for seg in profile.segments()
                )
            )
            mesh = check.shapes([ear])[0][1]
            self.assertGreaterEqual(plate.min_gap(mesh, 0.05), plate.bounding_box()[0])
            self.assertAlmostEqual(
                mesh.volume() / profile.thickness,
                profile.area,
                delta=profile.area * 0.001,
            )
            ties = [(x, sign) for x in base.arm.roll_core for sign in (-1, 1)]
            for hole, (x, sign) in zip(profile.holes[-4:], ties, strict=True):
                self.assertAlmostEqual(hole.at[0], x + base.split.bearing_shift + shift)
                self.assertAlmostEqual(
                    hole.at[1], arm.split.height + sign * base.arm.roll_tie
                )
            stations = tuple(
                x + base.split.bearing_shift for x in base.arm.roll_bearings
            )
            for slot, x in zip(
                profile.windows,
                stations
                + tuple(x - arm.split.drive_setback for x in base.compact.bolts),
                strict=True,
            ):
                self.assertAlmostEqual(slot.centroid[0], x + shift)

    def test_fixed_spring_ranges(self):
        for spring, low, high in balance.stock_ranges(self.arm):
            self.assertEqual(spring.minimum, spring.maximum)
            stock = spring.stock
            self.assertGreater(low.length, stock.free + stock.free_tolerance)
            self.assertLess(high.length, stock.max_length)
            self.assertLess(spring.high_pull(high.length), spring.max_load)
            self.assertEqual(spring.max_load, spring.count * stock.max_load)
        items = parts.items(self.arm)
        for axis, spring in (
            ("lift", self.arm.balance.lift),
            ("crank", self.arm.balance.crank),
        ):
            self.assertIn(spring.part, str(items))
            item = next(i for i in items if spring.part in i.part and i.where == axis)
            self.assertEqual(item.qty, spring.count)
        self.assertNotIn("stepper", str(items))
        # The twin lift coil has its own line, sheaves and strap eye on -y.
        lift = self.arm.balance.lift
        self.assertEqual(lift.count, 2)
        self.assertEqual(lift.lanes, (lift.lane, -lift.lane))
        self.assertAlmostEqual(lift.rate, 2 * lift.stock.rate)
        bodies, _ = tripod.assembly(self.arm)
        names = {p.name for p in bodies["turret"]}
        for tag in ("lift0", "lift1", "crank"):
            for part in ("_rib", "_pulley", "_return", "_lug", "_eye", "_sheave_axle"):
                self.assertIn(tag + part, names)
        straps = {p.name: p for p in bodies["upper_arm"] if "strap" in p.name}
        for name in ("shoulder_strap+", "shoulder_strap-"):
            self.assertIn(
                (self.arm.balance.lift_eye, 0),
                [h.at for h in straps[name].sheet.sheet.holes],
            )

    def test_drive_grid_against_independent_body_sums(self):
        lift, fold, valid = holding.grid(self.arm)
        self.assertEqual((fold.min(), fold.max()), self.arm.split.range)
        self.assertFalse(valid[-1, 0])
        self.assertTrue(valid[-1, -1])
        samples = {
            (a, b): check.measures(self.arm, a, b)
            for a, b in ((-20, 70), (104, 161), (48, 32))
        }
        for kg, peak in ((0, 3.76), (0.25, 3.04)):
            effort, reach = holding.loads(self.arm, lift, fold, kg)
            self.assertAlmostEqual(abs(effort[valid]).sum(axis=1).max(), peak, places=2)
            for (a, b), measured in samples.items():
                i = (lift == a) & (fold == b)
                self.assertAlmostEqual(
                    reach[i].item(), np.linalg.norm(measured["pinch"][0])
                )
                for j, name in enumerate(("lift_hold", "elbow_hold")):
                    # Sum the signed joint moments before taking drive magnitudes.
                    u, v, _ = (1 - kg) * measured["joint_hold"][0] + kg * measured[
                        "joint_hold"
                    ][1]
                    x, y = balance.slides(self.arm)
                    spring = y.pull(math.radians(a - b)).torque
                    expected = (
                        u + v / 2 - x.pull(math.radians(a)).torque - spring / 2,
                        -v - spring,
                    )
                    self.assertAlmostEqual(effort[i, j].item(), expected[j])
                    if not kg:
                        self.assertAlmostEqual(abs(expected[j]), measured[name][0])

    def test_captive_bank(self):
        a = self.arm
        s = a.split
        n, t = bank.axes(a, 0)
        pieces = {p.name: p for p in bank.components(a)}
        self.assertEqual(sum(k.endswith("_sensor_space") for k in pieces), 6)
        self.assertFalse(
            any(
                k.startswith("slide")
                or k.endswith(("_Hall", "_spring", "_magnet", "_guide"))
                for k in pieces
            )
        )
        self.assertEqual(sum(k.endswith("_nyloc") for k in pieces), 12)
        for p in pieces.values():
            if p.printed:
                self.assertEqual(len(p.geometry.decompose()), 1, p.name)
        case = pieces["bank1_STS3215"].geometry
        tray = pieces["bank_carrier"].geometry
        # The servo can be inserted radially until the two sleeves are fitted.
        self.assertGreater(case.min_gap(tray, s.wall), 0)
        self.assertAlmostEqual((case.translate(n * s.wall) ^ tray).volume(), 0)
        for direction in (bank.X, -bank.X, t, -t, -n):
            self.assertGreater((case.translate(direction * s.wall) ^ tray).volume(), 0)
        for j in range(2):
            keeper = pieces[f"bank1_keeper{j}_sleeve"].geometry
            self.assertGreater(case.min_gap(keeper, s.wall), 0)
            self.assertGreater((case.translate(n * s.wall) ^ keeper).volume(), 0)

    def test_mount_keeps_the_fixed_tube_bore_open(self):
        a = self.arm
        bore = a.tube.outer / 2 - a.tube.wall
        gauge = bank.rod(
            a, "gauge", bank.X * 0, bank.X * a.links["forearm"].length, bore
        ).geometry
        carrier = next(p for p in bank.components(a) if p.name == "bank_carrier")
        self.assertGreater(carrier.geometry.min_gap(gauge, a.tube.wall), 0)
        for name, obj in check.shapes(bank.components(a)):
            self.assertGreater(obj.min_gap(gauge, a.tube.wall), 0, name)

    def test_passive_interfaces(self):
        a = self.arm
        fixed = check.shapes(passive.fixed(a))
        rotating = check.shapes(bank.components(a))
        outer = [p for p in rotating if not p[0].endswith("_outer")]
        self.assertGreater(check.gap(outer, fixed)[0], 0.00045)
        self.assertGreater(passive.damping(a), 0)
        for speed in (-5, -0.1, 0.1, 5):
            self.assertGreater(passive.drag(a, 0, speed) * speed, 0)
        self.assertAlmostEqual(passive.drag(a, 1, 0), a.split.wire_rate)
        self.assertGreater(
            check.gap(
                [p for p in rotating if p[0] == "carrier_extension"],
                [p for p in rotating if p[0].endswith("_sensor_space")],
            )[0],
            0.00045,
        )

    def test_sensor_reservations(self):
        a = self.arm
        pieces = list(bank.components(a))
        carrier = next(p.geometry for p in pieces if p.name == "bank_carrier")
        exits = dict(wrist.sensor_exits(a))
        self.assertEqual(set(exits), set(range(6)))
        for i, point in exits.items():
            n, t = bank.axes(a, i)
            space = bank.reservation(a, i)
            self.assertFalse(space.printed)
            self.assertAlmostEqual(space.mass, a.split.sensor_mass)
            self.assertAlmostEqual(point[0], bank.ends(a)[1] + a.split.sensor_box[0])
            self.assertAlmostEqual((carrier ^ space.geometry).volume(), 0, places=12)
            radius, pitch = a.split.sensor_bolts
            for sign in (-1, 1):
                bolt = bank.ends(a)[1] * bank.X + radius * n + sign * pitch / 2 * t
                probe = bank.rod(
                    a, "bolt", bolt - a.split.collar * bank.X, bolt, 0.0015
                ).geometry
                self.assertGreater(probe.min_gap(carrier, 0.001), 0)
        bad = replace(a, split=replace(a.split, sensor_box=(0.052, 0.030, 0.025)))
        with self.assertRaisesRegex(spec.SpecError, "misses sensor space"):
            list(wrist.sensor_exits(bad))

    def test_packing_constraints(self):
        a = self.arm
        for change in (
            {"case_inner": a.tube.outer / 2},
            {"keepers": (0.004, 0.025)},
            {"sensor_bolts": (a.split.mount_radius, 0.01)},
            {"flange_offsets": (-0.025, 0.031)},
            {"line_compliance": 0},
        ):
            with self.subTest(change=change), self.assertRaises(spec.SpecError):
                layout.check_bank(replace(a, split=replace(a.split, **change)))
        self.assertLess(check.measures(a)["inertia"][2], 0.001616)  # sliding bank

    def test_passive_bank_and_rotating_shaft(self):
        a = self.arm
        bodies, _ = tripod.assembly(a)
        fore = bodies["forearm"]
        bank_parts = bodies["bank"]

        def roll(group):
            m, centre, tensor = parts.mass_properties(group)
            return tensor[0][0] + m * (centre[1] ** 2 + centre[2] ** 2)

        saved = roll(bank_parts)
        self.assertAlmostEqual(saved, 0.001137, places=6)
        self.assertFalse(
            any(
                p.name.startswith(
                    ("bank", "strike", "tube", "socket_journal", "wrist_collar")
                )
                for p in fore
            )
        )
        self.assertLess(check.measures(a)["inertia"][2], 0.00031)
        self.assertLess(roll(fore), check.measures(a)["inertia"][2])
        tube = next(p for p in fore if p.name == "torque_tube")
        np.testing.assert_allclose(tube.size[:2], (0.010, 0.009))
        self.assertAlmostEqual(tube.size[2], 0.48695)
        self.assertLess(math.degrees(a.split.roll_limit / shaft.stiffness(a)), 0.5)
        self.assertEqual(
            sum(
                p.name in ("inner_bearing", "outer_bearing", "tail_bearing")
                for p in bodies["elbow_hub"]
            ),
            3,
        )
        self.assertAlmostEqual(sum(p.mass for p in bank_parts), 0.6121, places=4)

    def test_leads_and_virtual_work(self):
        a = self.arm
        spans = shaft.Spans(a)
        self.assertTrue(np.allclose(spans.at(0)[0], 0))
        for q in np.radians([-76, -35, 0, 45, 76]):
            payout, lever = spans.at(q)
            h = 1e-6
            np.testing.assert_allclose(
                lever, (spans.at(q + h)[0] - spans.at(q - h)[0]) / (2 * h), atol=1e-9
            )
            for path, extra in zip(wrist.leads(a), payout, strict=True):
                fixed, eye = path[2:4]
                at = check.Rotation.from_rotvec(q * bank.X).apply(eye)
                self.assertAlmostEqual(
                    extra, math.dist(fixed, at) - math.dist(fixed, eye)
                )
        bodies, _ = tripod.assembly(a)
        fixed = [
            (k, m.translate(-a.split.height * bank.Z))
            for k, m in check.shapes(bodies["elbow_hub"])
            if "strike" in k or k == "tube"
        ]
        gaps = check.roll_gaps(
            a, fixed + check.shapes(bodies["bank"]), check.shapes(bodies["forearm"]), 9
        )
        for label, (gap, *_) in gaps.items():
            self.assertGreater(gap, a.tripod.clearance, label)

    def test_landing_levers(self):
        stop = stops.cushions(self.arm)[2]
        self.assertEqual(stop.commands, (0, 180))
        self.assertEqual(stop.torque(0, -1), 0)
        self.assertEqual(stop.torque(math.pi, 1), 0)
        self.assertGreater(stop.torque(stop.low, 0), 0)
        self.assertAlmostEqual(
            -stop.torque(stop.high, 0) / stop.torque(stop.low, 0),
            stop.closed_radius / stop.radius,
        )
        # Inside the screened lift band only the forearm floor caps the fold.
        s = self.arm.split
        self.assertEqual(layout.guide(self.arm, 90, 180), (180, 1))
        self.assertEqual(layout.guide(self.arm, 60, 180)[0], 60 - s.crank_min)
        self.assertEqual(layout.guide(self.arm, s.guided_lifts[0], 180)[1], 0)
        narrow = replace(self.arm, split=replace(s, guided_lifts=(85, 95)))
        self.assertEqual(layout.guide(narrow, 60, 180), (s.guide[0], 0))
        self.assertEqual(layout.guide(narrow, 90, 180), (180, 1))
        for change in ({"command": (0, 179)}, {"guided_lifts": (95, 108)}):
            with self.subTest(change=change), self.assertRaises(spec.SpecError):
                layout.configure(replace(self.arm, split=replace(s, **change)))

    def test_forearm_floor_from_spring_cable(self):
        a = self.arm
        s = a.split
        self.assertEqual(a.drive.crank_min, s.crank_min)
        bodies, _ = tripod.assembly(a)
        spacer = next(p for p in bodies["upper_arm"] if p.name == "drive_spacer0")
        self.assertAlmostEqual(
            layout.spacer_sweep(a),
            math.hypot(spacer.at[0], spacer.at[2]) + spacer.size[0],
        )
        floor = layout.crank_floor(a)
        self.assertGreaterEqual(s.crank_min, floor)
        self.assertLess(s.crank_min - floor, 1)
        slide = balance.slides(a)[1]
        sweep = layout.spacer_sweep(a)
        at = [
            layout.cable_gap(slide, math.radians(q), sweep, a.balance.cable_radius)
            for q in (floor, floor - 1)
        ]
        self.assertGreaterEqual(at[0], s.cable_gap)
        self.assertLess(at[1], s.cable_gap)
        bare = layout.crank_floor(replace(a, split=replace(s, cable_gap=0)))
        self.assertLess(bare, floor)
        self.assertGreater(bare, -102)
        base = spec.load()
        self.assertNotEqual(base.drive.crank_min, bare)
        with self.assertRaises(spec.SpecError):
            layout.configure(replace(base, split=replace(base.split, crank_min=-105)))

    def test_open_stop_clears_shifted_drive(self):
        bodies, hinges = tripod.assembly(self.arm)
        s = self.arm.split
        hub = check.shapes(bodies["elbow_hub"])
        drive_parts = [p for p in hub if p[0].startswith("fork_roll_")]
        strike = [p for p in hub if p[0].startswith("open_")]
        self.assertGreater(check.gap(drive_parts, strike)[0], 0)
        pose = check.frames(self.arm, hinges, s.lift, s.range[0])
        upper = check.shapes(bodies["upper_arm"])
        clearance = check.gap(
            check.transform(drive_parts, pose["elbow_hub"]),
            check.transform(upper, pose["upper_arm"]),
        )
        self.assertGreater(clearance[0], self.arm.compact.travel)

    def test_saddle_contact(self):
        bodies, hinges = tripod.assembly(self.arm)
        s = self.arm.split
        for i, (side, link) in enumerate((("open", "elbow_hub"), ("closed", "bank"))):
            strike = check.shapes(
                [p for p in bodies[link] if p.name == side + "_strike"]
            )
            rails = check.shapes(
                [p for p in bodies["upper_arm"] if p.name.startswith(side + "_stop")]
            )
            for fold in (s.range[i], s.command[i]):
                pose = check.frames(self.arm, hinges, s.lift, fold)
                for rail in rails:
                    gap = check.gap(
                        check.transform(strike, pose[link]),
                        check.transform([rail], pose["upper_arm"]),
                    )[0]
                    if fold == s.range[i]:
                        self.assertAlmostEqual(gap, 0)
                    else:
                        self.assertGreater(
                            gap, self.arm.stops.pad * self.arm.stops.compression
                        )

    def test_strike_at_arbitrary_bank_angles(self):
        bodies, hinges = tripod.assembly(self.arm)
        s = self.arm.split
        rim = [p for p in check.shapes(bodies["bank"]) if p[0] == "closed_strike"]
        rails = [
            p
            for p in check.shapes(bodies["upper_arm"])
            if p[0].startswith("closed_stop")
        ]
        for angle in (-s.bank_travel, -37, 13, s.bank_travel):
            pose = check.frames(self.arm, hinges, s.lift, s.range[1], bank_angle=angle)
            for rail in rails:
                g = check.gap(
                    check.transform(rim, pose["bank"]),
                    check.transform([rail], pose["upper_arm"]),
                )
                self.assertLess(g[0], 0.00006)

    def test_line_limits(self):
        a = self.arm
        self.assertAlmostEqual(tripod.compliance(a), a.split.line_compliance)
        self.assertEqual(tripod.limits(a)[0], 5)
        self.assertTrue(all(v > 0 for v in check.tracking(a).values()))
        self.assertTrue(all(v > 0 for v in check.loads(a).values()))
        with self.assertRaises(spec.SpecError):
            layout.configure(replace(a, split=replace(a.split, roll_limit=3.2)))
        self.assertAlmostEqual(
            drive.outlets(a)[1] - drive.outlets(a)[0], 2 * a.split.stagger
        )
        routes = check.routes(a, 4)
        # Full fist drives the pair past its continuous limit, unlike pinch.
        margin = routes.pop("Full fist continuous margin, free hand (N)")
        self.assertLess(margin, 0)
        self.assertAlmostEqual(
            margin, tripod.limits(a)[1][-1] - routes["Full fist pair tension (N)"]
        )
        self.assertTrue(all(v > 0 for v in routes.values()))
        self.assertGreater(routes["Minimum torque disk (Nm)"], a.tripod.test_torque)
        self.assertGreater(routes["Minimum housing bend (mm)"], a.tripod.bend * 1000)
        self.assertGreater(check.cable_gaps(a, 3)[0], a.tripod.clearance)
        stations = [check.shapes(bank.station(a, i)) for i in (0, 1)]
        self.assertGreater(check.gap(*stations)[0], 0)
        self.assertGreater(check.bank_cord_gap(a, check.shapes(bank.components(a))), 0)

    def test_wrist_load_limit(self):
        poses = list(payload.limits(self.arm, 4))
        self.assertGreater(min(kg for *_, kg in poses), 0)
        self.assertLess(min(kg for *_, kg in poses), 1)
        combined = list(payload.limits(self.arm, 4, include_roll=True))
        self.assertTrue(
            all(
                row[-1] <= wrist_only[-1] + 1e-9
                for row, wrist_only in zip(combined, poses, strict=True)
            )
        )
        self.assertAlmostEqual(min(kg for *_, kg in combined), 0.356, places=3)
        self.assertGreater(min(kg for _, _, roll, kg in poses if roll == 0), 1)

    def test_tradeoff(self):
        old = check.measures(spec.load())
        new = check.measures(self.arm)
        self.assertLess(new["inertia"][1], old["inertia"][1])
        self.assertLess(new["inertia"][0], old["inertia"][0])
        self.assertGreater(new["gravity"][1], old["gravity"][1])
