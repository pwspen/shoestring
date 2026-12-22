"""The through-tube variant is an isolated CAD study with no elbow stops."""

import math
import unittest
from dataclasses import replace
from itertools import combinations

from robot.arm import clearance, hubs, mesh, parts, rear, spec

BASE = spec.load()
ARM = rear.layout(BASE)


class RearTest(unittest.TestCase):
    def test_single_tube_and_capstans(self):
        self.assertFalse(ARM.bank.enabled)
        bodies, hinges = parts.assembly(ARM, closed=True, mounted=True)
        self.assertFalse(any(h.closes for h in hinges))
        self.assertIn("drum_fixed_0", {s.name for s in bodies["elbow_hub"]})
        self.assertEqual(ARM.joints[ARM.index["elbow_flex"]].range, (15, 180))
        self.assertEqual(BASE.joints[BASE.index["elbow_flex"]].range, (16, 176))
        self.assertEqual(BASE.links["forearm"].end, ARM.links["forearm"].end)
        self.assertEqual(
            hubs.elbow_sheet(BASE, hubs.layout(BASE)),
            hubs.elbow_sheet(ARM, hubs.layout(ARM)),
        )
        tube = bodies["forearm"][0]
        self.assertAlmostEqual(tube.at[0] - tube.size[2] / 2, -ARM.rear.tail)
        self.assertAlmostEqual(
            tube.at[0] + tube.size[2] / 2, ARM.links["forearm"].length - ARM.arm.bracket
        )
        self.assertTrue(all(x > 0 for x, _, _ in tube.cross_holes))
        self.assertEqual(
            sum(s.name.startswith("socket_drum") for s in bodies["forearm"]), 3
        )
        for p in ARM.links["forearm"].parts:
            self.assertEqual(p.at[0], ARM.rear.station)

    def test_upper_tube_and_tangent_ears(self):
        frame = hubs.layout(ARM)
        upper = ARM.links["upper_arm"]
        tube = parts.solids(ARM, upper)[0]
        end = tube.at[0] + tube.size[2] / 2
        self.assertAlmostEqual(upper.length - end, 0.006)
        self.assertAlmostEqual(upper.cut, 0.537)
        self.assertEqual(len(tube.cross_holes), 9)
        for (x, _, _), station in zip(
            tube.cross_holes[3:6], frame.elbow_clamp.stations, strict=True
        ):
            self.assertAlmostEqual(upper.length - x, station)
        for hole, through in zip(
            hubs.support_holes(ARM), tube.cross_holes[6:], strict=True
        ):
            self.assertAlmostEqual(upper.length + hole.at[0], through[0])
        ear = hubs.elbow_sheet(ARM, frame)
        arcs = [s for s in ear.segments() if s[0] == "arc"]
        self.assertEqual(len(arcs), 2)
        self.assertEqual(sorted(s[2] for s in arcs), [ARM.arm.edge, frame.outer])
        self.assertEqual(len(ear.holes), 4)
        self.assertEqual(frame.end_clamp, hubs.layout(BASE).end_clamp)

    def test_clamp_hardware_clears_fork(self):
        gaps = clearance.sweep(ARM)
        self.assertGreater(gaps["core to upper arm"], 2.6)
        self.assertGreater(gaps["fork to elbow clamp"], 1.9)
        # The smaller fork clears the old inset by less than a millimetre.
        close = replace(BASE, arm=replace(BASE.arm, first_bolt=0.015))
        self.assertAlmostEqual(
            clearance.sweep(rear.layout(close))["fork to elbow clamp"], 0.61, delta=0.01
        )

    def test_packaging_and_roll(self):
        for above in (False, True):
            a = rear.layout(BASE, above=above)
            bodies, _ = parts.assembly(a, closed=True, mounted=True)
            fork = bodies["elbow_hub"]
            self.assertLess(
                sum(s.mass for s in fork if s.name in ("fork_fork+", "fork_fork-")),
                0.36,
            )
            fixed = {s.name: mesh._solid(s) for s in fork}
            rotating = {
                s.name: mesh._solid(s)
                for s in bodies["forearm"]
                if not s.name.startswith("yoke")
            }
            for group in (fixed, rotating):
                for (n, x), (m, y) in combinations(group.items(), 2):
                    self.assertLess((x ^ y).volume(), 1e-12, (n, m))
            for n, x in rotating.items():
                # Concentric journals fit the race exactly. Avoid phase
                # differences between polygonal approximations of circles.
                angles = (0,) if n.startswith("socket_journal") else (-76, 0, 76)
                for angle in angles:
                    moved = x.rotate((angle, 0, 0)).translate(a.links["elbow_hub"].end)
                    for m, y in fixed.items():
                        self.assertLess((moved ^ y).volume(), 1e-12, (n, m, angle))
            self.assertGreater(min(clearance.sweep(a).values()), 0)

    def test_pedestal_moves_the_limit_to_the_frame(self):
        self.assertGreater(rear.fold_gap(ARM, 180), 10)
        self.assertGreater(rear.fold_gap(ARM, 182), 0)
        self.assertLess(rear.fold_gap(ARM, 183), 0)
        self.assertGreater(min(clearance.roll_balance_gaps(ARM).values()), 0)
        # Closed jaw against the current platform and the archived disc.
        bodies, _ = parts.assembly(ARM, closed=True, mounted=True)
        jaw = (
            mesh._solid(bodies["jaw"][0])
            .translate(ARM.claw_hinge(1))
            .rotate((0, 90, 0))
        )
        disc = mesh._solid(hubs.stationary(spec.linkage(BASE))[0])
        platform = [mesh._solid(s) for s in hubs.stationary(ARM)]
        elevation = math.radians(ARM.drive.crank_min)
        shoulder = ARM.arm.shoulder_height + hubs.layout(ARM).t + ARM.frame.pan_rise
        for fold in (180.57, 180.58):
            lift = elevation + math.radians(fold)
            x = (
                ARM.links["upper_arm"].length * math.cos(lift)
                + ARM.links["forearm"].length * math.cos(elevation)
                - ARM.rear.offset * math.sin(elevation)
            )
            z = (
                shoulder
                + ARM.links["upper_arm"].length * math.sin(lift)
                + ARM.links["forearm"].length * math.sin(elevation)
                + ARM.rear.offset * math.cos(elevation)
            )
            raised = jaw.translate((x, 0, z))
            for part in platform:
                self.assertLess((part ^ raised).volume(), 1e-12)
            # Retain the original mesh contact regression without the rise.
            flat = jaw.translate((x, 0, z - ARM.frame.pan_rise))
            self.assertEqual((disc ^ flat).volume() > 1e-12, fold == 180.58)
