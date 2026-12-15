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

    def test_drive_fits_under_axis_between_ears(self):
        bodies, _ = parts.assembly(ARM, closed=True, mounted=True)
        fork = {s.name: s for s in bodies["elbow_hub"]}
        height = ARM.links["elbow_hub"].end[2]
        pinion = fork["fork_roll_pinion"]
        self.assertAlmostEqual(height - pinion.at[2], hubs.roll_belt(ARM).centres)
        servo = fork["fork_roll_servo"]
        self.assertAlmostEqual(
            servo.at[2] + servo.size[2] / 2 - pinion.at[2],
            catalog.load().roll.servo_offset,
        )
        for name, s in fork.items():
            if name.startswith(
                ("fork_roll_belt", "fork_roll_strap", "fork_roll_servo")
            ):
                self.assertLess(s.at[2] + s.size[2] / 2, height, name)
        ears = [fork["fork_fork" + sign] for sign in "+-"]
        self.assertLess(sum(s.mass for s in ears), 0.475)
        self.assertLess(ears[0].size[2], 0.18)

    def test_plug_and_drive_solids_do_not_interpenetrate(self):
        bodies, _ = parts.assembly(ARM, closed=True, mounted=True)
        fixed = {s.name: mesh._solid(s) for s in bodies["elbow_hub"]}
        rotor = {
            s.name: mesh._solid(s)
            for s in bodies["forearm"]
            if not s.name.startswith("yoke")
        }
        for group in (fixed, rotor):
            for (n, x), (k, y) in combinations(group.items(), 2):
                # The inscribed tube polygon clips the nominally tangent
                # sleeve by 0.10 mm³. Check its exact chord independently.
                sleeve = {n, k} == {"tube", "socket_hardware0_support"}
                self.assertLess((x ^ y).volume(), 1.1e-10 if sleeve else 1e-12, (n, k))
        for roll in (*ARM.joints[ARM.index["forearm_roll"]].range, 0):
            for n, x in rotor.items():
                # Round shaft in an equal round bore. Rotating the mesh
                # alone would test two out-of-phase inscribed polygons.
                angle = 0 if n == "socket_shaft" else roll
                moved = x.rotate((angle, 0, 0)).translate(ARM.links["elbow_hub"].end)
                for k, y in fixed.items():
                    self.assertLess((moved ^ y).volume(), 1e-12, (n, k, roll))

    def test_near_base_at_table_height(self):
        pose = clearance.vertical_grasp(ARM)
        self.assertAlmostEqual(pose.fold, 179.4)
        self.assertAlmostEqual(pose.radius * 1000, 138.68, places=2)
        self.assertGreater(pose.base_gap, 0.012)
        self.assertAlmostEqual(pose.lift - pose.fold + pose.pitch, -90)
        self.assertGreater(clearance.vertical_grasp(ARM, 0.025).radius, pose.radius)
        limited = replace(
            ARM,
            joints=tuple(
                replace(j, range=(15, 177)) if j.drive else j for j in ARM.joints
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
