"""Assembly and approach regressions for the fork-mounted roll joint."""

import math
import unittest
from dataclasses import replace
from itertools import combinations

from robot.arm import catalog, clearance, hubs, mesh, parts, roll, roll_check, spec

ARM = spec.load()


class RollTest(unittest.TestCase):
    def test_belt_wrap_and_spring_reserve(self):
        belt = hubs.roll_belt(ARM)
        self.assertAlmostEqual(belt.length, catalog.load().inner_drive.length)
        self.assertAlmostEqual(belt.centres * 1000, 50.33, places=2)
        self.assertAlmostEqual(belt.large / belt.small, 2)
        self.assertGreater(belt.wrap * catalog.load().inner_drive.pinion / math.tau, 10)
        full = tuple(
            replace(j, range=(-90, 90)) if j.name == "forearm_roll" else j
            for j in ARM.joints
        )
        with self.assertRaisesRegex(spec.SpecError, "servo travel"):
            hubs.roll_belt(replace(ARM, joints=full))

    def test_stock_bores_and_hollow_bank_option(self):
        stock = catalog.load().roll
        with self.assertRaisesRegex(spec.SpecError, "blocks the bank"):
            replace(ARM, arm=replace(ARM.arm, roll_stub=True))
        bare = replace(
            ARM,
            arm=replace(ARM.arm, roll_stub=True),
            bank=replace(ARM.bank, enabled=False),
        )
        for design in (ARM, bare):
            items = [i.part for i in parts.items(design)]
            pinion = (
                catalog.load().inner_drive.part
                if design.inner_drive
                else stock.pinion_part
            )
            self.assertTrue(any(pinion in item for item in items))
            self.assertEqual(
                any(stock.driven_part in item for item in items), design.arm.roll_stub
            )
            bodies, _ = parts.assembly(design, closed=True, mounted=True)
            fork = {s.name: s for s in bodies["elbow_hub"]}
            shaft = fork["fork_roll_jackshaft"]
            self.assertEqual(shaft.size[0], fork["fork_roll_pinion"].size[1])
            for i in range(2):
                self.assertEqual(shaft.size[0], fork[f"fork_roll_bearing{i}"].size[1])
            self.assertEqual(
                fork["fork_roll_bearing0"].size[0],
                catalog.load().bearings["688"].outer / 2,
            )
            driven = next(s for s in bodies["forearm"] if s.name == "socket_driven")
            self.assertAlmostEqual(driven.at[0], fork["fork_roll_pinion"].at[0])
            self.assertAlmostEqual(
                driven.sheet.sheet.holes[0].diameter
                if driven.sheet
                else 2 * driven.size[1],
                stock.driven_bore
                if design.arm.roll_stub
                else catalog.load().bearings[stock.journal_bearing].bore,
            )

    def test_cartridge_is_inside_the_ears(self):
        bodies, _ = parts.assembly(ARM, closed=True)
        fork = {s.name: s for s in bodies["elbow_hub"]}
        self.assertEqual(len(fork), len(bodies["elbow_hub"]))
        height = ARM.links["elbow_hub"].end[2]
        pinion = fork["fork_roll_pinion"]
        servo = fork["fork_roll_servo"]
        self.assertAlmostEqual(
            math.hypot(pinion.at[1], pinion.at[2] - height), hubs.roll_belt(ARM).centres
        )
        self.assertLess(servo.at[2] + servo.size[2] / 2, height - ARM.tube.outer / 2)
        self.assertLess(abs(servo.at[1]) + servo.size[1] / 2, ARM.arm.core_sleeve / 2)
        self.assertAlmostEqual(
            pinion.at[1] - servo.at[1],
            servo.size[1] / 2 - catalog.load().roll.servo_offset,
        )
        self.assertEqual(parts.sheets(ARM)["roll_plate"][0], 2)
        self.assertFalse(any("strap" in k for k in fork))
        ears = [fork["fork_fork" + sign] for sign in "+-"]
        self.assertLess(sum(s.mass for s in ears), 0.362)
        self.assertLess(ears[0].size[2], 0.135)

    def test_tube_and_drive_solids_do_not_interpenetrate(self):
        bodies, _ = parts.assembly(ARM, closed=True, mounted=True)
        fixed = {s.name: mesh._solid(s) for s in bodies["elbow_hub"]}
        rotor = {
            s.name: mesh._solid(s)
            for s in parts.primitives(bodies["forearm"])
            if not s.name.startswith("yoke")
        }
        for group in (fixed, rotor):
            for (n, x), (k, y) in combinations(group.items(), 2):
                self.assertLess((x ^ y).volume(), 1e-12, (n, k))
        for rotation in (*ARM.joints[ARM.index["forearm_roll"]].range, 0):
            for n, x in rotor.items():
                # Round journal in an equal round bore. Rotating the mesh
                # alone would test two out-of-phase inscribed polygons.
                angle = 0 if n.startswith("socket_journal") else rotation
                moved = x.rotate((angle, 0, 0)).translate(ARM.links["elbow_hub"].end)
                for k, y in fixed.items():
                    self.assertLess((moved ^ y).volume(), 1e-12, (n, k, rotation))

    def test_roll_journals_and_yoke_fit_the_tube(self):
        bodies, _ = parts.assembly(ARM, closed=True, mounted=True)
        rotor = {s.name: s for s in parts.primitives(bodies["forearm"])}
        fixed = {s.name: s for s in bodies["elbow_hub"]}
        tube = rotor["tube"]
        self.assertEqual(rotor["socket_driven"].material, "petg")
        springs = [p for n, p in rotor.items() if n.startswith("socket_spring")]
        self.assertEqual(len(springs), 4)
        self.assertTrue(all(p.material == "steel" for p in springs))
        for i, plate in enumerate(("back", "front")):
            journal = rotor[f"socket_journal{i}"]
            bearing = fixed[f"fork_roll_race{i}"]
            mount = fixed["fork_roll_" + plate]
            self.assertEqual(journal.material, "steel")
            (seat,) = mount.sheet.sheet.holes
            self.assertEqual(seat.kind, "seat")
            self.assertAlmostEqual(seat.pilot, 0.0498)
            self.assertAlmostEqual(journal.at[0], bearing.at[0])
            self.assertAlmostEqual(bearing.at[0], mount.at[0])
            self.assertAlmostEqual(journal.size[1], tube.size[0])
            self.assertAlmostEqual(journal.size[0], bearing.size[1])
            self.assertAlmostEqual(
                mount.sheet.sheet.holes[0].diameter, 2 * bearing.size[0]
            )
        for sign in "+-":
            ear = rotor["yoke_yoke" + sign]
            self.assertAlmostEqual(abs(ear.at[1]) - ear.size[1] / 2, tube.size[0])
            for i, hole in enumerate(ear.sheet.sheet.holes[1:]):
                bolt = rotor[f"yoke_hardware{i}_bolt"]
                self.assertAlmostEqual(
                    bolt.at[0], ARM.links["forearm"].length - hole.at[0]
                )
                self.assertAlmostEqual(bolt.at[2], hole.at[1])
                self.assertLess((mesh._solid(bolt) ^ mesh._solid(ear)).volume(), 1e-12)

    def test_installation_stroke_and_removal(self):
        gaps = roll_check.access(ARM)
        self.assertGreater(gaps["driver to cradle"], 0.4)
        self.assertGreater(gaps["input to output"], 1)
        self.assertGreater(gaps["paddle to pocket"], 0.5)
        self.assertGreater(gaps["magnet carrier to aperture"], 0.7)
        self.assertGreater(gaps["belt to ear"], 1.5)
        self.assertGreater(gaps["shaft extraction to ear"], 1)
        self.assertEqual(len(list(roll_check.prints(ARM))), 5)
        old, new, grams = roll_check.comparison(ARM)
        self.assertLess(new, old)
        self.assertGreater(grams, 25)

    def test_tension_and_spring_failures(self):
        belt = hubs.roll_belt(ARM)
        m = roll.layout(ARM, belt)
        self.assertGreater(m.wall, 0.002)
        self.assertGreater(m.solid_margin, 0.0015)
        self.assertGreater(m.overload, 2 * ARM.compact.pretension)
        self.assertLess(m.span_force, 2 * ARM.compact.pretension)
        for changes in (
            {"installed": 0.019},
            {"installed": 0.015},
            {"pretension": 35},
            {"travel": 0.003},
            {"capture": 0.010},
            {"lash": 0.0},
            {"arm": 0.022},
            {"reader": (0.001, 0.01, 0.01)},
        ):
            with self.subTest(changes=changes), self.assertRaises(spec.SpecError):
                roll.layout(replace(ARM, compact=replace(ARM.compact, **changes)), belt)

    def test_near_base_at_table_height(self):
        ground = clearance.vertical_grasp(ARM)
        self.assertAlmostEqual(ground.radius * 1000, 300.22, places=2)
        self.assertAlmostEqual(ground.lift - ground.fold, -95, delta=0.01)
        height = ARM.frame.pan_rise
        pose = clearance.vertical_grasp(ARM, height)
        self.assertAlmostEqual(pose.fold, 174)
        self.assertAlmostEqual(pose.radius * 1000, 143.27, places=2)
        self.assertGreater(pose.base_gap, 0.012)
        self.assertAlmostEqual(pose.lift - pose.fold + pose.pitch, -90)
        self.assertLess(
            clearance.vertical_grasp(ARM, height + 0.025).radius, pose.radius
        )
        limited = replace(
            ARM,
            joints=tuple(
                replace(j, range=(16, 171)) if j.drive else j for j in ARM.joints
            ),
        )
        self.assertGreater(
            clearance.vertical_grasp(limited, height).radius, pose.radius + 0.039
        )

    def test_closed_vertical_hand_clears_yoke_on_final_approach(self):
        bodies, _ = parts.assembly(ARM, closed=True, mounted=True)
        wrist = ARM.links["forearm"].end
        palm = [mesh._solid(s) for s in bodies["hand"]]
        ears = [
            mesh._solid(s) for s in bodies["forearm"] if s.name.startswith("yoke_yoke")
        ]
        # At maximum lift, bend the wrist to keep the hand vertical.
        for fold in range(165, 181):
            pitch = fold - 105 - 90
            for hand in palm:
                moved = hand.rotate((0, -pitch, 0)).translate(wrist)
                for ear in ears:
                    self.assertLess((moved ^ ear).volume(), 1e-12, fold)
