import math
import unittest
from dataclasses import replace

from robot.arm import cad, clearance, hubs, parts, spec, stops

ARM = spec.load()


class StopsTest(unittest.TestCase):
    def test_limits_are_virtual(self):
        self.assertEqual(
            [stop.commands for stop in stops.cushions(ARM)],
            [(-144, 144), (-26, 105), (18, 174), (-95, math.inf)],
        )
        for tripod in (False, True):
            bodies, _ = cad.assembly(ARM, three_finger=tripod)
            for solids in bodies.values():
                for part in solids:
                    self.assertNotRegex(
                        part.name,
                        "pan_(block|dog|pad)|chock|split_collar|elbow_(dog|pad)|lift_.*pad|crank_pad|dog_tie",
                    )
        self.assertIn("virtual only", cad.bom(ARM))

    def test_crank_wraps_its_mounts_and_eye(self):
        from robot.arm.sheet import wrap

        crank = hubs.crank_sheet(ARM, hubs.layout(ARM))
        self.assertEqual(
            (crank.outline, crank.corners), wrap(crank.holes, ARM.arm.edge)
        )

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

    def test_slide_sweep_and_unsafe_deep_fold(self):
        gaps = clearance.folded_gaps(ARM)
        self.assertGreater(min(gaps.values()), 0)
        self.assertGreater(gaps["tube to shoulder"], 23)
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

    def test_orders_only_flat_patterns_for_angles(self):
        from robot.arm.sheet import dxf

        bom = cad.bom(ARM)
        self.assertIn("| web_angle | 4 |", bom)
        self.assertNotIn("crank_angle", bom)
        self.assertNotIn("| web_angle_rise |", bom)
        self.assertIn("| slide_cheek | 2 |", bom)
        sheets = parts.sheets(ARM)
        web = sheets["balance_web"][1]
        self.assertEqual(
            dxf(web).count("\nLINE\n"),
            len(web.outline) + sum(len(w.outline) for w in web.windows),
        )
        # Only the pedestal clamp passes through ground. No pan stop.
        holes = sheets["ground"][1].holes
        self.assertEqual(len(holes), ARM.frame.pan_ties)
        self.assertTrue(all("Countersink" in h.note for h in holes))
        notes = [h.note for h in sheets["balance_plate"][1].holes]
        self.assertEqual(notes.count("angle foot"), 2)
        self.assertEqual(notes.count("web to U angle"), 2)
        self.assertNotIn("pan dog", notes)
        self.assertEqual(len(hubs.angle_feet(ARM, hubs.layout(ARM))), 8)
        self.assertFalse(
            {"pan_dog", "pan_block", "lift_chock", "crank_chock"} & sheets.keys()
        )
