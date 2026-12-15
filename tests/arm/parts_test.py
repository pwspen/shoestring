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
        # 6061, 1.5 x 0.035 in, 516.6 mm from the rear saddle to the tongue.
        self.assertAlmostEqual(tube.mass, 0.145, places=3)
        self.assertEqual(tube.inertia[1], tube.inertia[2])
        self.assertLess(tube.inertia[0], tube.inertia[1])

    def test_tube_must_fit_between_its_hubs(self):
        text = spec.DEFAULT.read_text().replace(
            "end = [0.5736, 0, 0]", "end = [0.6, 0, 0]"
        )
        text = text.replace("x = 0.5736", "x = 0.6")
        import tempfile
        from pathlib import Path

        with tempfile.NamedTemporaryFile("w", suffix=".toml", delete=False) as file:
            file.write(text)
        arm = spec.load(Path(file.name))
        with self.assertRaisesRegex(SpecError, "leave .* mm for a 457.2 mm tube"):
            parts.solids(arm, arm.links["forearm"])

    def test_motor_lumps_keep_their_mass(self):
        bodies, _ = parts.assembly(ARM)
        turret = bodies["turret"]
        motors = [s for s in turret if s.material == "motor"]
        self.assertEqual(len(motors), 6)  # three GIMs, each a housing and a boss
        self.assertAlmostEqual(sum(s.mass for s in motors), 3 * 0.48, places=6)
        servos = [s for s in bodies["forearm"] if s.material == "motor"]
        self.assertEqual(len(servos), 4)
        self.assertAlmostEqual(sum(s.mass for s in servos), 4 * 0.055, places=6)
        # The lift and elbow motors face each other across the arm.
        lift = next(s for s in turret if s.name == "lift_motor")
        elbow = next(s for s in turret if s.name == "elbow_motor")
        self.assertAlmostEqual(lift.at[1], -elbow.at[1])
        self.assertGreater(lift.at[1], 0.05)

    def test_sheets_weigh_what_their_outlines_say(self):
        for name, (qty, part) in parts.sheets(ARM).items():
            self.assertGreater(qty, 0, name)
            if part.stock == "al6061_0p8mm":
                self.assertAlmostEqual(part.mass, 0.00379, places=5)
            else:
                self.assertGreater(part.mass, 0.01, name)
            self.assertLess(part.mass, 0.25 if name == "turret_base" else 0.2, name)
        bodies, _ = parts.assembly(ARM, closed=True)
        plate = next(s for s in bodies["upper_arm"] if s.name == "shoulder_plate+")
        assert plate.sheet
        self.assertAlmostEqual(plate.mass, plate.sheet.sheet.mass)
        self.assertEqual(plate.sheet.plane, "XZ")
        # On the saddle's land, which starts at the tube's crown.
        self.assertAlmostEqual(plate.sheet.offset, ARM.tube.outer / 2 + ARM.arm.saddle)

    def test_saddles_straddle_the_lift_axis(self):
        L = hubs.layout(ARM)
        bodies, _ = parts.assembly(ARM, closed=True)
        tube = bodies["upper_arm"][0]
        self.assertAlmostEqual(tube.at[0] - tube.size[2] / 2, -0.033)
        saddles = [
            s for s in bodies["upper_arm"] if s.name.startswith("shoulder_saddle")
        ]
        self.assertEqual(len(saddles), 4)
        for s in saddles:
            self.assertTrue(s.printed)
            self.assertEqual(s.channel, ARM.tube.outer / 2)
            length, height, width = s.size
            # A block with the tube's half bore out of it.
            block = length * (width * height - math.pi * s.channel**2 / 2)
            self.assertAlmostEqual(s.volume, block, places=8)
            self.assertAlmostEqual(abs(s.at[1]), height / 2)
            self.assertAlmostEqual(height, ARM.tube.outer / 2 + ARM.arm.saddle)
            lo, hi = L.saddles[0 if "rear" in s.name else 1]
            self.assertAlmostEqual(s.at[0] - length / 2, lo)
            self.assertAlmostEqual(s.at[0] + length / 2, hi)
            self.assertGreater(min(abs(lo), abs(hi)), 0.016)
        self.assertEqual([round(1000 * u) for u in L.shoulder_u], [-24, 24, 42])
        self.assertAlmostEqual(L.shoulder_u[-1], ARM.arm.lift_anchor)
        self.assertAlmostEqual(L.shoulder_bolt, 0.065)

    def test_lift_plate_wrap_and_jig_registration(self):
        L = hubs.layout(ARM)
        plate = hubs.plate_sheet(ARM, L)
        jig = hubs.shoulder_jig_sheet(ARM, L)
        self.assertEqual(len(plate.holes), 9)
        for guide, bolt in zip(jig.holes, L.shoulder_u, strict=True):
            self.assertAlmostEqual(guide.at[0] + L.saddles[0][0], bolt)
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
        # The motors mirror across the arm's centre plane; the +y crank ring
        # sits on the lift hub's journal, inside the lift motor's boss face.
        self.assertAlmostEqual(L.lift_face, -L.elbow_face)
        self.assertAlmostEqual(L.lift_face, 0.062)
        self.assertGreater(L.ring_y, ARM.tube.outer / 2 + 2 * L.t)
        self.assertLess(L.ring_y + 0.007, L.lift_face)
        self.assertAlmostEqual(L.ring_y, L.bridge + L.crank_y)
        # The blade fits the bore corner to corner and its tongue takes an 8 mm pin.
        self.assertLess(math.hypot(L.blade_h / 2, L.t / 2), L.inner)
        self.assertEqual(L.tongue, 0.012)
        self.assertEqual(len(L.bolt_u), 3)
        self.assertLess(L.core_x[1], ARM.arm.socket)

    def test_discs_reach_both_bosses_and_screws_fit(self):
        layout = hubs.layout(ARM)
        bodies, _ = parts.assembly(ARM, closed=True)
        items = parts.items(ARM)
        c = catalog.load()
        motor = c.motors["gim8108"]
        assert motor.output_holes
        # The boss screw heads are counterbored into the plate and the crank,
        # standing proud of the +y plate at least a millimetre off the tube.
        plate = hubs.plate_sheet(ARM, layout)
        sunk = [h for h in plate.holes if "counterbore" in h.note]
        self.assertEqual(len(sunk), motor.output_holes.count)
        proud = c.bolts["m3"].head[1] - ARM.arm.sink
        self.assertLessEqual(proud, ARM.arm.saddle - 0.001)
        for body, prefix, start, side, motor_name, engagement in (
            (
                "upper_arm",
                "shoulder_journal",
                layout.outer + ARM.arm.saddle + layout.t,
                1,
                "lift",
                3.4,
            ),
            ("elbow_flex_crank", "disc", layout.ring_y + layout.t, -1, "elbow", 4.0),
        ):
            y = start
            for disc in bodies[body]:
                if disc.name.startswith(prefix):
                    self.assertAlmostEqual(side * disc.at[1] - disc.size[1] / 2, y)
                    y += disc.size[1]
            self.assertAlmostEqual(y, layout.lift_face)
            screw = next(
                i
                for i in items
                if i.part.startswith("bolt m3")
                and i.where.endswith(f"to the {motor_name} motor")
            )
            grip = y - start + layout.t - ARM.arm.sink
            thread = float(screw.part.split()[-1]) - grip
            self.assertAlmostEqual(1000 * thread, engagement)
            self.assertLess(thread, motor.output_holes.depth)

    def test_missing_crank_shim_breaks_symmetry(self):
        drive = replace(ARM.drive, crank_discs=ARM.drive.crank_discs[:-1])
        joints = tuple(replace(j, drive=drive) if j.drive else j for j in ARM.joints)
        with self.assertRaisesRegex(SpecError, "centre the two motor faces"):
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
        self.assertEqual(len(tree), len(ARM.joints))
        self.assertEqual(len(hinges), len(ARM.joints) + 9)  # crank, four rods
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
        self.assertAlmostEqual(length, 0.468)
        self.assertAlmostEqual(rod[0].mass, 0.041202, places=6)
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
        # Only M3 and the flush M6 bridge bolts, and two bearing sizes anywhere.
        sizes = {
            p.split()[1]
            for p in parts_
            if p.startswith(("bolt", "shoulder", "bearing"))
        }
        self.assertEqual(
            sizes, {"m3", "m6_csk", "s5", "s6", "s8", "625", "688", "6808"}
        )

    def test_balance(self):
        shoulder, elbow = parts.balance(ARM)
        self.assertGreater(shoulder, elbow)
        self.assertLess(shoulder, ARM.motors["gim8108"].continuous)
        self.assertLess(elbow, ARM.motors["gim8108"].continuous)
        self.assertTrue(math.isclose(shoulder, 7.405, abs_tol=0.01))
