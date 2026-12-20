"""External arm uses the same installation in analysis, SolidCraft and Newton."""

import math
import unittest
from dataclasses import replace

from robot.arm import cad, parts, spec, stops, tripod
from robot.arm.split import bank, check, drive, layout, payload, wrist


class SplitTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.load(split=True)

    def test_installed_parts(self):
        b, _ = tripod.assembly(self.arm)
        names = {part.name for group in b.values() for part in group}
        self.assertNotIn("elbow_axle", names)
        self.assertFalse(any("belt" in n or "idler" in n.lower() for n in names))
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
            sum(s.mass for s in b["forearm"] if s.name.startswith("slide")), 0.7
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

    def test_captive_bank(self):
        a = self.arm
        s = a.split
        n, t = bank.axes(a, 0)
        pieces = {p.name: p for p in bank.components(a)}
        self.assertEqual(sum(k.endswith("_guide") for k in pieces), 6)
        self.assertEqual(sum(k.endswith("_nyloc") for k in pieces), 12)
        self.assertEqual(len(bank.pin_holes(a)), 2)
        for p in pieces.values():
            if p.printed:
                self.assertEqual(len(p.geometry.decompose()), 1, p.name)
        case = pieces["slide1_STS3215"].geometry
        tray = pieces["slide1_carriage"].geometry
        # The servo can be inserted radially until the two sleeves are fitted.
        self.assertGreater(case.min_gap(tray, s.wall), 0)
        self.assertAlmostEqual((case.translate(n * s.wall) ^ tray).volume(), 0)
        for direction in (bank.X, -bank.X, t, -t, -n):
            self.assertGreater((case.translate(direction * s.wall) ^ tray).volume(), 0)
        for j in range(2):
            keeper = pieces[f"slide1_keeper{j}_sleeve"].geometry
            self.assertGreater(case.min_gap(keeper, s.wall), 0)
            self.assertGreater((case.translate(n * s.wall) ^ keeper).volume(), 0)
        for sign, side in ((-1, "rear"), (1, "front")):
            plate = pieces[f"slide_{side}_bulkhead"].geometry
            at_stop = tray.translate(sign * bank.X * s.travel / 2)
            self.assertAlmostEqual((at_stop ^ plate).volume(), 0, places=12)
            self.assertGreater(
                (at_stop.translate(sign * bank.X * s.wall / 2) ^ plate).volume(), 0
            )
            self.assertGreater(
                case.translate(sign * bank.X * s.travel / 2).min_gap(plate, s.wall), 0
            )

    def test_packing_constraints(self):
        a = self.arm
        for change in (
            {"case_inner": a.tube.outer / 2},
            {"keepers": (0.004, 0.025)},
            {"rail_seat": a.split.collar},
        ):
            with self.subTest(change=change), self.assertRaises(spec.SpecError):
                layout.check_bank(replace(a, split=replace(a.split, **change)))
        self.assertLess(check.measures(a)["inertia"][2], 0.00173)  # prior split arm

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
        self.assertEqual(layout.guide(self.arm, 90, 180), (180, 1))
        self.assertLess(layout.guide(self.arm, 60, 180)[0], 160)
        with self.assertRaises(spec.SpecError):
            layout.configure(
                replace(self.arm, split=replace(self.arm.split, command=(0, 179)))
            )

    def test_saddle_contact(self):
        bodies, hinges = tripod.assembly(self.arm)
        s = self.arm.split
        for i, (side, link) in enumerate(
            (("open", "elbow_hub"), ("closed", "forearm"))
        ):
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

    def test_line_limits(self):
        a = self.arm
        self.assertAlmostEqual(tripod.compliance(a) * a.split.spring, 1)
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
        for travel in (0, a.split.travel):
            stations = [check.shapes(bank.station(a, i, travel)) for i in (0, 1)]
            self.assertGreater(check.gap(*stations)[0], 0)

    def test_wrist_load_limit(self):
        poses = list(payload.limits(self.arm, 4))
        self.assertGreater(min(kg for *_, kg in poses), 0)
        self.assertLess(min(kg for *_, kg in poses), 1)
        self.assertGreater(min(kg for _, _, roll, kg in poses if roll == 0), 1)

    def test_tradeoff(self):
        old = check.measures(spec.load())
        new = check.measures(self.arm)
        self.assertLess(new["inertia"][1], old["inertia"][1])
        self.assertGreater(new["inertia"][0], old["inertia"][0])
        self.assertGreater(new["gravity"][1], old["gravity"][1])
