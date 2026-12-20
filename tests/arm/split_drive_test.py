"""Installed fork, bearing stack and opposing reference drive."""

import unittest
from dataclasses import replace

from robot.arm import capstan, catalog, hubs, spec, tripod
from robot.arm.split import check, export, takeoff


class DriveTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.load(split=True)
        bodies, _ = tripod.assembly(cls.arm)
        cls.upper, cls.fork, cls.turret = (
            {p.name: p for p in bodies[k]} for k in ("upper_arm", "elbow_hub", "turret")
        )

    def test_direct_stack(self):
        self.assertFalse(any(k.startswith("drive_spacer") for k in self.fork))
        self.assertFalse(any(k.startswith("clamp_rail") for k in self.upper))
        self.assertEqual(
            sum(k.startswith("shoulder_return_hub") for k in self.upper), 2
        )
        front = -self.fork["fork_fork-"].sheet.offset
        for key in (
            "fork_land0",
            "fork_land1",
            "journal_pack-1_1",
            "journal_pack-1_0",
            "drum_hub_5",
            "split_drum_fixed_0",
        ):
            part = self.fork[key].sheet
            self.assertAlmostEqual(front, -part.offset - part.sheet.thickness)
            front = -part.offset
        plane = hubs.elbow_plane(self.arm)
        self.assertAlmostEqual(plane, 0.06135)
        self.assertAlmostEqual(self.turret["elbow_capstan_pinion"].at[1], -plane)
        self.assertAlmostEqual(
            -self.fork["split_drum_fixed_0"].at[1] + self.arm.capstan.track, plane
        )
        route = list(capstan.routes(self.arm))[1]
        for sign in (1, -1):
            _, end = capstan.strand(self.arm, route, sign)
            self.assertAlmostEqual(end[1], -plane + sign * self.arm.capstan.track)
        self.assertLess(
            max(capstan.bearing_loads(self.arm).values()),
            catalog.load().bearings["6708"].static_load,
        )
        bad = replace(self.arm, split=replace(self.arm.split, journal_layers=4))
        with self.assertRaises(spec.SpecError):
            hubs.shoulder_motors(bad)

    def test_ties_and_bolts(self):
        for side in (-1, 1):
            plate = self.upper["elbow_ear+" if side == 1 else "elbow_ear-"].sheet
            for i, h in enumerate(plate.sheet.holes[-3:]):
                rod = self.upper[f"rail_tie{i}_rod"]
                self.assertAlmostEqual(plate.to_plane(h.at)[0], rod.at[0])
            for i in range(6):
                nut = self.fork[f"drum_{side}_{i}_nut"]
                shank = self.fork[f"drum_{side}_{i}_shank"]
                self.assertGreater(
                    abs(shank.at[1]) + shank.size[2] / 2,
                    abs(nut.at[1]) + nut.size[2] / 2,
                )
                head = self.fork[f"drum_{side}_{i}_head"]
                self.assertGreater(
                    abs(head.at[1]) - head.size[2] / 2,
                    abs(plate.offset + plate.sheet.thickness / 2)
                    + plate.sheet.thickness / 2
                    + hubs.elbow_stack(self.arm).thin_play / 2,
                )

    def test_spring_loop(self):
        c = self.arm.split.counterweight
        self.assertGreater(takeoff.reserve(self.arm), 0)
        for sign in (-1, 1):
            cord = self.upper[f"reference_strand{sign}"]
            self.assertAlmostEqual(cord.at[1], c.lane + sign * c.channel)
            self.assertAlmostEqual(cord.at[2], sign * c.radius)
        driver_mesh = self.fork["reference_driver"].geometry
        for i in range(6):
            bolt = check.shapes([self.fork[f"drum_1_{i}_shank"]])[0][1]
            self.assertGreater(driver_mesh.min_gap(bolt, 0.001), 0)
        follower = self.upper["reference_follower"].geometry
        for hole in takeoff.fasteners(self.arm):
            x, z = hole.at
            self.assertFalse(follower.ray_cast((x, 0, z), (x, 2 * c.lane, z)))
        for driver in (True, False):
            wheel = takeoff.wheel(self.arm, driver)
            self.assertEqual(len(wheel.geometry.decompose()), 1)
            self.assertAlmostEqual(wheel.size[0], 2 * (c.radius + c.rim))
        self.assertGreater(
            check.loads(self.arm)["Reference slack side at nominal peak (N)"], 0
        )

    def test_pinion_print(self):
        part = export.pinion(self.arm, self.turret.values())
        self.assertEqual(len(part.decompose()), 1)
        self.assertAlmostEqual(part.bounding_box()[4] - part.bounding_box()[1], 0.036)
        self.assertEqual(self.turret["elbow_capstan_pinion"].material, "petg")
