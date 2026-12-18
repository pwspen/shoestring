import math
import unittest
from dataclasses import replace

from robot.arm import catalog, hubs, parts, spec
from robot.arm.spec import SpecError

ARM = spec.load()


class PartsTest(unittest.TestCase):
    def test_tube_mass_from_section(self):
        tube = next(
            s for s in parts.solids(ARM, ARM.links["upper_arm"]) if s.name == "tube"
        )
        # 6061, 1.5 x 0.035 in, 557 mm from the rear cut to the elbow clamp.
        self.assertAlmostEqual(tube.mass, 0.1560, places=4)
        self.assertEqual(tube.inertia[1], tube.inertia[2])
        self.assertLess(tube.inertia[0], tube.inertia[1])

    def test_tube_must_fit_between_its_hubs(self):
        text = spec.DEFAULT.read_text().replace(
            "end = [0.523, 0, 0]", "end = [0.6, 0, 0]"
        )
        text = text.replace("x = 0.523", "x = 0.6")
        import tempfile
        from pathlib import Path

        with tempfile.NamedTemporaryFile("w", suffix=".toml", delete=False) as file:
            file.write(text)
        arm = spec.load(Path(file.name))
        with self.assertRaisesRegex(SpecError, "leave .* mm for a 586.6 mm tube"):
            parts.solids(arm, arm.links["forearm"])

    def test_motor_lumps_keep_their_mass(self):
        bodies, _ = parts.assembly(ARM)
        turret = bodies["turret"]
        motors = [s for s in turret if s.material == "motor"]
        self.assertEqual(len(motors), 6)  # three GIMs, each a housing and a boss
        self.assertAlmostEqual(sum(s.mass for s in motors), 3 * 0.48, places=6)
        servos = [s for s in bodies["forearm"] if s.material == "motor"]
        self.assertEqual(len(servos), ARM.bank.count)
        self.assertAlmostEqual(sum(s.mass for s in servos), ARM.bank.count * 0.055)
        servos = [s for s in bodies["elbow_hub"] if s.material == "motor"]
        self.assertEqual(len(servos), 1)
        self.assertAlmostEqual(sum(s.mass for s in servos), 0.055, places=6)
        # The lift and elbow motors face each other across the arm.
        lift = next(s for s in turret if s.name == "lift_motor")
        elbow = next(s for s in turret if s.name == "elbow_motor")
        self.assertAlmostEqual(lift.at[1] + elbow.at[1], -0.00005)
        self.assertGreater(lift.at[1], 0.05)

    def test_sheets_weigh_what_their_outlines_say(self):
        for name, (qty, part) in parts.sheets(ARM).items():
            self.assertGreater(qty, 0, name)
            if part.part_of and part.stock == ARM.frame.angle_sheet:
                self.assertGreater(part.mass, 0)
            elif part.stock == "al6061_0p8mm":
                self.assertAlmostEqual(
                    part.mass,
                    0.00379 if name.startswith("crank") else 0.00260,
                    places=5,
                )
            else:
                self.assertGreater(part.mass, 0.003, name)
            self.assertLess(
                part.mass,
                {
                    "fork_ear": 0.27,
                    "fork_ear_tapped": 0.27,
                    "ground": 0.7,
                    "balance_plate": 0.45,
                    "balance_web": 0.30,
                }.get(name, 0.2),
                name,
            )
        bodies, _ = parts.assembly(ARM, closed=True)
        plate = next(s for s in bodies["upper_arm"] if s.name == "shoulder_plate+")
        assert plate.sheet
        self.assertAlmostEqual(plate.mass, plate.sheet.sheet.mass)
        self.assertEqual(plate.sheet.plane, "XZ")
        self.assertAlmostEqual(
            plate.sheet.offset, ARM.tube.outer / 2 + hubs.layout(ARM).t
        )

    def test_sheet_clamps_share_tangents_and_hole_centres(self):
        L = hubs.layout(ARM)
        bodies, _ = parts.assembly(ARM, closed=True)
        tube = bodies["upper_arm"][0]
        self.assertAlmostEqual(tube.at[0] - tube.size[2] / 2, -0.033)
        self.assertFalse(any(s.printed for s in bodies["upper_arm"]))
        for link, prefix, clamp in (
            ("upper_arm", "shoulder_strap", L.shoulder),
            ("upper_arm", "elbow_ear", L.elbow_clamp),
        ):
            for sign in ("+", "-"):
                part = next(s for s in bodies[link] if s.name == prefix + sign)
                assert part.sheet
                self.assertAlmostEqual(abs(part.at[1]) - part.size[1] / 2, L.outer)
                if clamp.tapped and sign == "-":
                    holes = part.sheet.sheet.holes
                    self.assertEqual(tuple(h.at[0] for h in holes), clamp.stations)
                    for h in holes:
                        self.assertEqual(h.kind, "tap")
                        self.assertAlmostEqual(
                            h.diameter, catalog.load().bolts["m3"].tap_drill
                        )
                    continue
                self.assertEqual(
                    tuple(h for h in part.sheet.sheet.holes if h.kind == "clearance"),
                    clamp.holes(),
                )
        self.assertEqual([round(1000 * u) for u in L.shoulder.stations], [-24, 24, 42])
        self.assertAlmostEqual(L.shoulder.stations[-1], ARM.arm.lift_anchor)
        self.assertAlmostEqual(L.shoulder.bolt, 0.055)
        self.assertAlmostEqual(L.end_clamp.bolt, 0.055)

    def test_clamp_hardware_tracks_both_tube_walls(self):
        L = hubs.layout(ARM)
        bodies, _ = parts.assembly(ARM, closed=True)
        for link, count in (("upper_arm", 6), ("forearm", 0)):
            solids = bodies[link]
            tube = solids[0]
            self.assertEqual(len(tube.cross_holes), count)
            for x, z, r in tube.cross_holes:
                self.assertEqual(z, 0)
                self.assertAlmostEqual(r, 0.0017)
                self.assertLess(abs(x - tube.at[0]) + r, tube.size[2] / 2)
                row = [s for s in solids if s.at[0] == x and "hardware" in s.name]
                (shank,) = [s for s in row if s.name.endswith("_bolt")]
                (head,) = [s for s in row if s.name.endswith("_head")]
                nuts = [s for s in row if s.name.endswith("_nut")]
                self.assertLess(shank.size[0], r)
                self.assertAlmostEqual(
                    shank.at[1] + shank.size[1] / 2, head.at[1] - head.size[1] / 2
                )
                end = shank.at[1] - shank.size[1] / 2
                if shank.name.startswith("shoulder_"):
                    self.assertFalse(nuts)
                    self.assertAlmostEqual(end, -L.outer)
                    self.assertAlmostEqual(
                        shank.mass + head.mass,
                        catalog.load().bolts["m3"].mass(L.shoulder.bolt),
                    )
                else:
                    (nut,) = nuts
                    self.assertLessEqual(end, nut.at[1] - nut.size[2] / 2)
                (support,) = [s for s in row if s.name.endswith("_support")]
                self.assertEqual(support.at[1], 0)
                self.assertLessEqual(
                    math.hypot(support.size[2] / 2, support.size[0]), L.inner
                )
                self.assertAlmostEqual(support.size[2], 0.0354)
                self.assertEqual(support.size[:2], tuple(v / 2 for v in ARM.drive.rod))

    def test_lift_strap_refuses_trapped_screw_heads(self):
        for clearance in (0.0055, 0.014):
            arm = replace(ARM, arm=replace(ARM.arm, head_clearance=clearance))
            with self.assertRaisesRegex(SpecError, "lift screw"):
                parts.solids(arm, arm.links["upper_arm"])

    def test_crush_sleeves_fit_the_chord_not_the_diameter(self):
        L = hubs.layout(ARM)
        chord = 2 * math.sqrt(L.inner**2 - (ARM.drive.rod[0] / 2) ** 2)
        self.assertEqual(L.shoulder.support, L.end_clamp.support)
        pack = L.end_clamp.support
        self.assertAlmostEqual(pack.available, chord)
        self.assertAlmostEqual(pack.length, 0.0354)
        self.assertAlmostEqual(chord - pack.length, 0.000044094, places=8)
        with self.assertRaisesRegex(SpecError, "crush sleeve"):
            hubs.crush_sleeve(ARM, L.inner - 0.00003)
        with self.assertRaisesRegex(SpecError, "crush sleeve"):
            hubs.crush_sleeve(ARM, L.inner + 0.00006)

    def test_lift_plate_wrap_and_jig_registration(self):
        L = hubs.layout(ARM)
        plate = hubs.plate_sheet(ARM, L)
        jig = hubs.jig_sheet(ARM, L.shoulder, "shoulder_jig")
        self.assertEqual(len(plate.holes), 9)
        for guide, bolt in zip(jig.holes, L.shoulder.stations, strict=True):
            self.assertAlmostEqual(guide.at[0] + L.shoulder.start, bolt)
            self.assertIn((bolt, 0), [h.at for h in plate.holes])
        arcs = [s for s in plate.segments() if s[0] == "arc"]
        self.assertCountEqual([round(s[1][0] * 1000) for s in arcs], [-24, 0, 0, 42])
        for _, centre, radius, *_ in arcs:
            if math.hypot(*centre) < 1e-9:
                self.assertAlmostEqual(radius, 0.020 + ARM.arm.edge / 2)
            else:
                self.assertAlmostEqual(radius, ARM.arm.edge)

    def test_layout_stacks(self):
        L = hubs.layout(ARM)
        # The fork ears clear the upper-arm tube and the rod end rides outboard of them.
        self.assertGreater(L.fork_inner, ARM.tube.outer / 2)
        self.assertLess(L.rod_y, -(L.fork_inner + L.t))
        self.assertLess(L.crank_y, L.rod_y)
        self.assertLess(L.elbow_face, L.crank_y)
        self.assertAlmostEqual(L.elbow_face, -0.062)
        self.assertAlmostEqual(L.lift_face, 0.06195)
        self.assertGreater(L.ring_y, ARM.tube.outer / 2 + 2 * L.t)
        self.assertLess(L.ring_y + 0.007, L.lift_face)
        self.assertAlmostEqual(L.ring_y, L.bridge + L.crank_y)
        self.assertAlmostEqual(L.fork_inner - L.outer - L.t, 0.0016)
        self.assertEqual(len(L.end_clamp.stations), 3)
        self.assertLess(L.core_x[1], ARM.arm.socket)

    def test_roll_blocks_and_hubs_capture_the_shaft(self):
        stub = replace(
            ARM,
            arm=replace(ARM.arm, roll_stub=True),
            bank=replace(ARM.bank, enabled=False),
        )
        L = hubs.layout(stub)
        bodies, _ = parts.assembly(stub)
        fork, rotor = (
            {s.name: s for s in parts.primitives(bodies[k])}
            for k in ("elbow_hub", "forearm")
        )
        self.assertFalse(any(s.printed for s in [*fork.values(), *rotor.values()]))
        stock = catalog.load().roll
        for i, sign in enumerate((-1, 1)):
            block = fork[f"fork_roll_block{i}"]
            self.assertEqual(block.sheet.sheet.holes[0].diameter, stock.bore)
            plate = fork["fork_roll_back" if i == 0 else "fork_roll_front"]
            self.assertEqual(plate.sheet.plane, "YZ")
            self.assertEqual(
                [h.at for h in block.sheet.sheet.holes],
                [h.at for h in plate.sheet.sheet.holes[:5]],
            )
            self.assertAlmostEqual(
                block.at[0] - plate.at[0], sign * (block.size[0] + plate.size[0]) / 2
            )
            shim = rotor[f"socket_shim{sign:+}"]
            hub = rotor[f"socket_hub{sign:+}"]
            self.assertAlmostEqual(
                shim.at[0] - block.at[0], sign * (block.size[0] + shim.size[2]) / 2
            )
            self.assertAlmostEqual(
                hub.at[0] - shim.at[0], sign * (hub.size[2] + shim.size[2]) / 2
            )
            slot = fork["fork_fork+"].sheet.sheet.windows[i]
            self.assertAlmostEqual(slot.centroid[0], plate.at[0])
            self.assertAlmostEqual(
                slot.bounds[1][0] - slot.bounds[0][0], L.t + ARM.arm.roll_fit
            )
        self.assertEqual(rotor["socket_shaft"].size, (stock.bore / 2, stock.shaft, 0))
        self.assertEqual(parts.sheets(stub)["roll_plug"][0], ARM.arm.plug_layers)
        self.assertAlmostEqual(L.core_bolt - 2 * L.fork_inner - L.t, 0.00465)
        self.assertEqual(sum(s.name.endswith("_support") for s in fork.values()), 4)

    def test_discs_reach_both_bosses_and_screws_fit(self):
        layout = hubs.layout(ARM)
        bodies, _ = parts.assembly(ARM, closed=True)
        items = parts.items(ARM)
        c = catalog.load()
        motor = c.motors["gim8108"]
        assert motor.output_holes
        plate = hubs.plate_sheet(ARM, layout)
        self.assertFalse(any("counterbore" in h.note for h in plate.holes))
        strap = next(s for s in bodies["upper_arm"] if s.name == "shoulder_strap+")
        assert strap.sheet
        reliefs = [h for h in strap.sheet.sheet.holes if h.kind == "plain"]
        self.assertEqual(len(reliefs), 2)
        head, height = c.bolts["m3"].head
        self.assertGreater(layout.t, height)
        for h in plate.holes:
            if "GIM boss" in h.note and abs(h.at[1]) < ARM.arm.edge + head / 2:
                self.assertTrue(
                    any(
                        math.dist(r.at, h.at) + head / 2 < r.diameter / 2
                        for r in reliefs
                    )
                )
        for body, prefix, start, side, motor_name, engagement in (
            (
                "upper_arm",
                "shoulder_journal",
                layout.outer + 2 * layout.t,
                1,
                "lift",
                3.45,
            ),
            ("elbow_flex_crank", "disc", layout.ring_y + layout.t, -1, "elbow", 4.0),
        ):
            y = start
            for disc in bodies[body]:
                if disc.name.startswith(prefix):
                    self.assertAlmostEqual(side * disc.at[1] - disc.size[1] / 2, y)
                    y += disc.size[1]
            self.assertAlmostEqual(
                y, layout.lift_face if side > 0 else -layout.elbow_face
            )
            screw = next(
                i
                for i in items
                if i.part.startswith("bolt m3")
                and i.where.endswith(f"to the {motor_name} motor")
            )
            grip = y - start + layout.t - (ARM.arm.sink if side < 0 else 0)
            thread = float(screw.part.split()[-1]) - grip
            self.assertAlmostEqual(1000 * thread, engagement)
            self.assertLess(thread, motor.output_holes.depth)

    def test_missing_crank_shim_breaks_symmetry(self):
        drive = replace(ARM.drive, crank_discs=ARM.drive.crank_discs[:-1])
        joints = tuple(replace(j, drive=drive) if j.drive else j for j in ARM.joints)
        with self.assertRaisesRegex(SpecError, "motor face offset"):
            hubs.layout(replace(ARM, joints=joints))

    def test_mass_properties(self):
        two = [
            parts.Solid(
                "a", "box", (0.1, 0.1, 0.1), (0.0, 0.0, 0.0), "x", "petg", 1000
            ),
            parts.Solid(
                "b", "box", (0.1, 0.1, 0.1), (1.0, 0.0, 0.0), "x", "petg", 1000
            ),
        ]
        mass, com, tensor = parts.mass_properties(two)
        self.assertAlmostEqual(mass, 2.0)
        self.assertAlmostEqual(com[0], 0.5)
        # Two point-ish masses 1 m apart: m·d² each about the centre, plus their own.
        self.assertAlmostEqual(tensor[1][1], 2 * 0.25 + 2 * two[0].inertia[1])
        self.assertAlmostEqual(tensor[0][0], 2 * two[0].inertia[0])
        self.assertAlmostEqual(tensor[0][1], 0.0)

    def test_assembly_lumps_the_rod_drive_or_keeps_it(self):
        lumped, tree = parts.assembly(ARM)
        closed, hinges = parts.assembly(ARM, closed=True)
        self.assertEqual(len(tree), len(ARM.joints) + 1)
        self.assertEqual(len(hinges), len(ARM.joints) + 10)  # crank, four rods
        self.assertEqual(
            [h.name for h in hinges if h.closes],
            [f"elbow_flex_lug{i}" for i in ("", 2, 3, 4)],
        )
        self.assertFalse(next(h for h in hinges if h.name == "elbow_flex").driven)

        def total(bodies):
            return sum(s.mass for solids in bodies.values() for s in solids)

        self.assertAlmostEqual(total(lumped), total(closed), places=9)
        rod = closed["elbow_flex_rod"]
        self.assertAlmostEqual(
            sum(s.mass for s in rod if "nut" not in s.name),
            2 * 0.027 + rod[0].mass,
            places=9,
        )
        outer, inner, length = rod[0].size
        self.assertAlmostEqual(2 * outer, 0.0079375)
        self.assertAlmostEqual(2 * inner, 0.0046355)
        self.assertAlmostEqual(length, 0.488)
        self.assertAlmostEqual(rod[0].mass, 0.042962, places=6)
        # The crank is centred and the lugs are mirrored across the arm.
        crank = next(h for h in hinges if h.name == "elbow_flex_crank")
        lug = next(h for h in hinges if h.name == "elbow_flex_lug")
        lug2 = next(h for h in hinges if h.name == "elbow_flex_lug2")
        self.assertAlmostEqual(crank.at[1], 0.0)
        self.assertAlmostEqual(lug.child_at[1], -hubs.layout(ARM).fork_planes[0])
        self.assertAlmostEqual(
            lug2.child_at[1], hubs.layout(ARM).fork_planes[0]
        )  # the mirrored rod

    def test_driven_hinges_carry_their_rotor(self):
        rotor = ARM.motors["gim8108"].rotor
        tree = {h.name: h for h in parts.assembly(ARM)[1]}
        closed = {h.name: h for h in parts.assembly(ARM, closed=True)[1]}
        self.assertAlmostEqual(tree["shoulder_lift"].armature, rotor)
        self.assertAlmostEqual(tree["elbow_flex"].armature, rotor)
        # Closed, the elbow motor turns the crank, not the elbow hinge.
        self.assertEqual(closed["elbow_flex"].armature, 0.0)
        self.assertAlmostEqual(closed["elbow_flex_crank"].armature, rotor)
        # A servo behind a series spring leaves its rotor on the horn side.
        self.assertEqual(tree["wrist_flex"].armature, 0.0)

    def test_items(self):
        items = parts.items(ARM)
        parts_ = {i.part for i in items}
        self.assertIn("bearing 688", parts_)
        self.assertIn("bearing 625", parts_)
        self.assertIn("POS6 male steel M6 × 1 RH", parts_)
        self.assertTrue(all(i.qty > 0 for i in items))
        # Standard catalogue fastener and loose bearing families.
        sizes = {
            p.split()[1]
            for p in parts_
            if p.startswith(("bolt", "shoulder", "bearing"))
        }
        self.assertEqual(
            sizes,
            {
                "m3",
                "m4",
                "6708",
                "m6",
                "m6_csk",
                "s5",
                "s6",
                "625",
                "626",
                "688",
                "6808",
            },
        )

    def test_fork_through_bolts_and_cross_sleeves(self):
        fork = {s.name: s for s in parts.solids(ARM, ARM.links["elbow_hub"])}
        self.assertFalse(any(name.endswith("shank") for name in fork))
        m6 = catalog.load().bolts["m6"]
        for i, (x, z) in enumerate(ARM.drive.pins):
            prefix = f"fork_pin{i}_"
            sleeve = fork[prefix + "cross"]
            self.assertEqual(sleeve.at, (x, 0, z))
            self.assertEqual(
                sleeve.size, (ARM.drive.rod[0] / 2, 0.0031, ARM.arm.core_sleeve)
            )
            bolt, head, nut = (fork[prefix + part] for part in ("bolt", "head", "nut"))
            seat = head.at[1] - head.size[1] / 2
            self.assertAlmostEqual(seat, -nut.at[1] - nut.size[2] / 2)
            self.assertAlmostEqual(
                seat,
                hubs.layout(ARM).fork_planes[i] + 0.0045 + ARM.drive.fork_stacks[i][1],
            )
            self.assertEqual(bolt.at[::2], (x, z))
            self.assertEqual(bolt.size[0], m6.diameter / 2)
            self.assertAlmostEqual(bolt.at[1] + bolt.size[1] / 2, seat)
            self.assertAlmostEqual(
                bolt.mass + head.mass, m6.mass(ARM.drive.fork_bolts[i])
            )
            self.assertGreaterEqual(bolt.size[1] - 2 * seat - nut.size[2], 2 * m6.pitch)

    def test_balance(self):
        shoulder, elbow = parts.balance(ARM)
        self.assertGreater(shoulder, elbow)
        # The metal fork requires balance even without payload.
        self.assertGreater(shoulder, ARM.motors["gim8108"].continuous)
        self.assertLess(shoulder, ARM.motors["gim8108"].peak)
        self.assertLess(elbow, ARM.motors["gim8108"].continuous)
        self.assertTrue(math.isclose(shoulder, 13.225, abs_tol=0.01))
