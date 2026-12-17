"""Assembly and approach regressions for the fork-mounted roll joint."""

import math
import unittest
from dataclasses import replace
from itertools import combinations

from robot.arm import catalog, clearance, hubs, mesh, parts, spec

ARM = spec.load()


class RollTest(unittest.TestCase):
    def test_belt_wrap_and_spring_reserve(self):
        belt = hubs.roll_belt(ARM)
        self.assertAlmostEqual(belt.length, catalog.load().roll.belt[2])
        self.assertAlmostEqual(belt.centres * 1000, 55.82, places=2)
        self.assertAlmostEqual(belt.large / belt.small, 2)
        self.assertGreater(belt.wrap * catalog.load().roll.pinion / math.tau, 10)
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
            self.assertTrue(any(stock.pinion_part in item for item in items))
            self.assertEqual(
                any(stock.driven_part in item for item in items), design.arm.roll_stub
            )
            bodies, _ = parts.assembly(design, closed=True, mounted=True)
            fork = {s.name: s for s in bodies["elbow_hub"]}
            shaft = fork["fork_roll_jackshaft"]
            self.assertEqual(shaft.size[0], fork["fork_roll_pinion"].size[1])
            for i in range(2):
                self.assertEqual(shaft.size[0], fork[f"fork_roll_626_{i}"].size[1])
            driven = next(s for s in bodies["forearm"] if s.name == "socket_driven")
            self.assertAlmostEqual(driven.at[0], fork["fork_roll_pinion"].at[0])
            self.assertAlmostEqual(
                2 * driven.size[1],
                stock.driven_bore
                if design.arm.roll_stub
                else catalog.load().bearings["6708"].bore,
            )

    def test_drive_fits_above_axis(self):
        bodies, _ = parts.assembly(ARM, closed=True, mounted=True)
        fork = {s.name: s for s in bodies["elbow_hub"]}
        height = ARM.links["elbow_hub"].end[2]
        pinion = fork["fork_roll_pinion"]
        self.assertAlmostEqual(pinion.at[2] - height, hubs.roll_belt(ARM).centres)
        servo = fork["fork_roll_servo"]
        self.assertAlmostEqual(
            pinion.at[2] - servo.at[2] + servo.size[2] / 2,
            catalog.load().roll.servo_offset,
        )
        for name, s in fork.items():
            if name.startswith(
                ("fork_roll_belt", "fork_roll_strap", "fork_roll_servo")
            ):
                self.assertGreater(s.at[2] - s.size[2] / 2, height, name)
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
        for roll in (*ARM.joints[ARM.index["forearm_roll"]].range, 0):
            for n, x in rotor.items():
                # Round journal in an equal round bore. Rotating the mesh
                # alone would test two out-of-phase inscribed polygons.
                angle = 0 if n.startswith("socket_journal") else roll
                moved = x.rotate((angle, 0, 0)).translate(ARM.links["elbow_hub"].end)
                for k, y in fixed.items():
                    self.assertLess((moved ^ y).volume(), 1e-12, (n, k, roll))

    def test_roll_journals_and_yoke_fit_the_tube(self):
        bodies, _ = parts.assembly(ARM, closed=True, mounted=True)
        rotor = {s.name: s for s in parts.primitives(bodies["forearm"])}
        fixed = {s.name: s for s in bodies["elbow_hub"]}
        tube = rotor["tube"]
        self.assertEqual(rotor["socket_driven"].material, "petg")
        self.assertEqual(rotor["socket_spring_pack"].material, "steel")
        for i, plate in enumerate(("back", "front")):
            journal = rotor[f"socket_journal{i}"]
            bearing = fixed[f"fork_roll_race{i}"]
            mount = fixed["fork_roll_" + plate]
            self.assertEqual(journal.material, "steel")
            self.assertTrue(all(h.kind == "clearance" for h in mount.sheet.sheet.holes))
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

    def test_near_base_at_table_height(self):
        pose = clearance.vertical_grasp(ARM)
        self.assertAlmostEqual(pose.fold, 174)
        self.assertAlmostEqual(pose.radius * 1000, 143.27, places=2)
        self.assertGreater(pose.base_gap, 0.012)
        self.assertAlmostEqual(pose.lift - pose.fold + pose.pitch, -90)
        self.assertLess(clearance.vertical_grasp(ARM, 0.025).radius, pose.radius)
        limited = replace(
            ARM,
            joints=tuple(
                replace(j, range=(16, 171)) if j.drive else j for j in ARM.joints
            ),
        )
        self.assertGreater(
            clearance.vertical_grasp(limited).radius, pose.radius + 0.039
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
