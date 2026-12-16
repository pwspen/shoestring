import math
import unittest
from dataclasses import replace

from robot.arm import clearance, hubs, mesh, parts, spec, stops

# Contact tests exercise the optional stopped fork and its shorter tube.
BASE = spec.load()
ARM = replace(
    BASE,
    arm=replace(BASE.arm, elbow_stops=True),
    links=BASE.links | {"upper_arm": replace(BASE.links["upper_arm"], cut=0.5366)},
)


class StopsTest(unittest.TestCase):
    def test_elbow_stop_ties_pass_the_flared_ears(self):
        bodies, _ = parts.assembly(ARM, True, mounted=True)
        ear = mesh._solid(
            next(s for s in bodies["upper_arm"] if s.name == "elbow_ear+")
        )
        stop = stops.cushions(ARM)[2]
        self.assertEqual(stop.commands, (18, 174))
        self.assertAlmostEqual(stop.stroke, 0.0006)
        origin = ARM.links["upper_arm"].end
        for tie in bodies["elbow_hub"]:
            if tie.name.startswith("dog_tie"):
                model = mesh._solid(tie)
                for angle in range(
                    round(math.degrees(stop.low)), round(math.degrees(stop.high)) + 1
                ):
                    posed = model.rotate((0, angle, 0)).translate(origin)
                    self.assertLess((posed ^ ear).volume(), 1e-12, (angle, tie.name))

    def test_damping_only_on_approach(self):
        for stop in stops.cushions(ARM):
            for sign, limit, command in (
                (1, stop.low, stop.commands[0]),
                (-1, stop.high, stop.commands[1]),
            ):
                if not math.isfinite(limit):
                    continue
                self.assertEqual(stop.torque(math.radians(command), -sign), 0)
                q = limit + sign * stop.travel / 2
                static = sign * stop.torque(q, 0)
                self.assertGreater(static, 0)
                self.assertAlmostEqual(sign * stop.torque(q, sign), static)
                self.assertGreater(sign * stop.torque(q, -sign), static)

    def test_impact_work_includes_drive(self):
        lift = stops.cushions(ARM)[1]
        energy, force = lift.impact(2.33, 3, -22)
        self.assertAlmostEqual(energy, 10.485 + 22 * lift.travel)
        self.assertAlmostEqual(force * lift.stroke, energy)
        self.assertGreater(force, 3500)

    def test_metal_and_pad_contact(self):
        """Actual cut contours, including recesses. Just short of the limit
        only foam overlaps. One degree beyond it metal must interfere."""
        bodies, _ = parts.assembly(ARM, True, mounted=True)
        bodies["base"] = hubs.stationary(ARM)
        z = ARM.arm.shoulder_height
        deck = hubs.layout(ARM).t
        elbow = ARM.links["upper_arm"].length

        def solid(body, name):
            return mesh._solid(next(s for s in bodies[body] if s.name == name))

        for index, sign, stationary, metal, pad, mobile, striker, origin in (
            (
                0,
                -1,
                "base",
                "pan_block3",
                "pan_pad1",
                "turret",
                "pan_dog0",
                (0, 0, deck),
            ),
            (
                0,
                1,
                "base",
                "pan_block3",
                "pan_pad-1",
                "turret",
                "pan_dog0",
                (0, 0, deck),
            ),
            (
                1,
                -1,
                "turret",
                "lift_chock+",
                "lift_lower_pad",
                "upper_arm",
                "lift_split_collar",
                (0, 0, z),
            ),
            (
                1,
                1,
                "turret",
                "balance_web+",
                "lift_upper_pad",
                "upper_arm",
                "lift_split_collar",
                (0, 0, z),
            ),
            (
                2,
                -1,
                "upper_arm",
                "elbow_ear+",
                "elbow_pad1_-1",
                "elbow_hub",
                "elbow_dog1",
                (elbow, 0, 0),
            ),
            (
                2,
                1,
                "upper_arm",
                "elbow_ear+",
                "elbow_pad1_1",
                "elbow_hub",
                "elbow_dog1",
                (elbow, 0, 0),
            ),
            (
                3,
                -1,
                "turret",
                "crank_chock",
                "crank_pad",
                "elbow_flex_crank",
                "crank",
                (0, 0, z),
            ),
        ):
            with self.subTest(stop=pad):
                stop = stops.cushions(ARM)[index]
                face = solid(stationary, metal)
                cushion = solid(stationary, pad)
                target = solid(mobile, striker)
                limit = math.degrees(stop.low if sign < 0 else stop.high)
                free = stop.commands[0 if sign < 0 else 1]
                self.assertLess((face ^ cushion).volume(), 1e-11)
                for angle in (free, limit - sign, limit, limit + sign):
                    turn = (
                        (0, 0, angle)
                        if index == 0
                        else (0, angle if index == 2 else -angle, 0)
                    )
                    moved = target.rotate(turn).translate(origin)
                    self.assertEqual(
                        (face ^ moved).volume() > 1e-10, angle == limit + sign, angle
                    )
                    self.assertEqual(
                        (cushion ^ moved).volume() > 1e-10, angle != free, angle
                    )

    def test_slide_sweep_and_unsafe_deep_fold(self):
        gaps = clearance.folded_gaps(ARM)
        self.assertGreater(min(gaps.values()), 0)
        # The tall striking tab is outboard of the returning tube. Its
        # old all-width 86 mm square reported an 8 mm overlap here.
        self.assertGreater(gaps["tube to shoulder"], 27)
        self.assertGreater(gaps["hand to deck"], 4)
        joints = list(ARM.joints)
        joints[1] = replace(joints[1], range=(-29, 120))
        joints[2] = replace(joints[2], range=(15, 175))
        self.assertLess(clearance.folded_gaps(ARM, guided=False)["hand to pan"], 0)
        original = ARM.links["forearm"]
        far = replace(
            original,
            parts=tuple(replace(p, at=(0.275, *p.at[1:])) for p in ARM.rear.mockups),
        )
        hub = replace(ARM.links["elbow_hub"], end=(0, 0, 0.06))
        unsafe = replace(
            ARM,
            joints=tuple(joints),
            links=ARM.links | {"elbow_hub": hub, "forearm": far},
        )
        unsafe_gaps = clearance.folded_gaps(unsafe)
        self.assertLess(unsafe_gaps["tube to shoulder"], 0)
        self.assertLess(unsafe_gaps["motor to transfer"], 0)

    def test_collar_clears_bent_feet_through_lift(self):
        collar = mesh._solid(hubs.arm_stops(ARM)[0][0])
        feet = [
            mesh._solid(s).translate((0, 0, -ARM.arm.shoulder_height))
            for s in hubs.angle_feet(ARM, hubs.layout(ARM))
        ]
        low, high = ARM.joints[ARM.index["shoulder_lift"]].range
        for degree in range(int(low), int(high) + 1):
            posed = collar.rotate((0, -degree, 0))
            for foot in feet:
                self.assertLess((posed ^ foot).volume(), 1e-12)

    def test_orders_only_flat_patterns_for_angles(self):
        from robot.arm import cad
        from robot.arm.sheet import dxf

        bom = cad.bom(ARM)
        self.assertIn("| web_angle | 6 |", bom)
        self.assertIn("| crank_angle | 1 |", bom)
        self.assertNotIn("| web_angle_rise |", bom)
        self.assertIn("| slide_cheek | 2 |", bom)
        sheets = parts.sheets(ARM)
        web = sheets["balance_web"][1]
        self.assertEqual(
            dxf(web).count("\nLINE\n"),
            len(web.outline) + sum(len(w.outline) for w in web.windows),
        )
        self.assertEqual(sheets["ground"][1].holes, sheets["pan_block"][1].holes)
