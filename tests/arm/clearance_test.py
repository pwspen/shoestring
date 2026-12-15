import math
import unittest
from dataclasses import replace

from robot.arm import clearance, hubs, parts, spec

ARM = spec.load()


class LinkageTest(unittest.TestCase):
    def test_full_fold_and_roll_envelope(self):
        self.assertEqual(ARM.joints[ARM.index["elbow_flex"]].range, (15, 175))
        gaps = clearance.sweep(ARM)
        for pair, gap in gaps.items():
            self.assertGreater(gap, 1.0, pair)
        self.assertGreater(gaps["servo to upper arm"], 3)
        self.assertGreater(gaps["rod to elbow pin"], 3)
        self.assertGreater(gaps["bridge to lift"], 6)

    def test_fold_requires_shoulder_clearance(self):
        # SolidCraft confirms this contact near full fold.
        low = clearance.sweep(ARM, lift=36)
        self.assertLess(low["forearm to pan at 36° lift"], 0)
        self.assertLess(low["forearm to turret base at 36° lift"], 0)
        down = clearance.sweep(ARM, lift=-20)
        self.assertLess(down["rod to turret base at -20° lift"], 0)
        self.assertGreater(min(clearance.sweep(ARM, lift=120).values()), 0)

    def test_b_pin_gap_is_reached_over_both_lower_legs(self):
        gaps = clearance.sweep(ARM)
        bodies, _ = parts.assembly(ARM, closed=True)
        q = math.radians(160)  # horizontal lift, both B pins straight down
        for sign, label in ((-1, "side-"), (1, "side+")):
            side = next(s for s in bodies["turret"] if s.name == label)
            head = next(
                s for s in bodies["elbow_flex_crank"] if s.name == f"pin1_{sign}head"
            )
            x, y, z = head.at
            self.assertAlmostEqual(x * math.cos(q) + z * math.sin(q), 0)
            below = x * math.sin(q) - z * math.cos(q)
            self.assertAlmostEqual(below, ARM.drive.crank)
            self.assertGreater(below - head.size[0], hubs.layout(ARM).side_half)
            gap = sign * (side.at[1] - y) - (side.size[1] + head.size[1]) / 2
            self.assertAlmostEqual(gap * 1000, gaps["B pin to turret side"])
        self.assertAlmostEqual(gaps["B pin to turret side"], 1.037)
        self.assertAlmostEqual(gaps["B pin to turret bend"], 5.474)
        self.assertAlmostEqual(gaps["B pin to motor and screws"], 6.25)

    def test_original_servo_station_hits_upper_tube(self):
        f = ARM.links["forearm"]
        close = replace(
            f, parts=tuple(replace(p, at=(0.14, *p.at[1:])) for p in f.parts)
        )
        arm = replace(ARM, links={**ARM.links, "forearm": close})
        self.assertLess(clearance.sweep(arm)["servo to upper arm"], 0)

    def test_every_crank_pin_matches_its_fork_and_holes(self):
        bodies, hinges = parts.assembly(ARM, closed=True)
        pins = [h for h in hinges if h.parent == "elbow_flex_crank"]
        lugs = [h for h in hinges if h.closes]
        self.assertEqual(len(pins), 4)
        self.assertEqual(len(lugs), 4)
        self.assertEqual(len({pin.at[1] for pin in pins}), 4)
        layout = hubs.layout(ARM)
        for plate in (hubs.crank_sheet, hubs.ring_sheet, hubs.fork_sheet):
            holes = {hole.at for hole in plate(ARM, layout).holes if hole.kind == "tap"}
            self.assertEqual(holes, set(ARM.drive.pins))
        for pin, lug in zip(pins, lugs):
            self.assertEqual(pin.child, lug.parent)
            self.assertEqual(pin.at[::2], lug.child_at[::2])
            self.assertAlmostEqual(pin.at[1] + lug.at[1], lug.child_at[1])
            self.assertLess(abs(lug.at[1]), 0.00025)
            eye = next(s for s in bodies[pin.child] if s.name == "eye1")
            self.assertEqual(eye.at, lug.at)
            self.assertEqual(lug.at[::2], (ARM.links["upper_arm"].length, 0))
        for degrees in range(15, 176):
            fold = math.radians(degrees)
            arms = ARM.drive.arms(fold)
            self.assertAlmostEqual(sum(a * a for a in arms), 2 * ARM.drive.crank**2)
            for h, a in zip(pins, arms):
                x, _, z = h.at
                self.assertAlmostEqual(a, z * math.cos(fold) - x * math.sin(fold))

    def test_moments_match_rotated_closed_linkage(self):
        bodies, hinges = parts.assembly(ARM, closed=True)
        props = {k: parts.mass_properties(v) for k, v in bodies.items()}
        lift, x, z = parts.gravity_moments(ARM)
        self.assertAlmostEqual(
            math.degrees(math.atan2(z, x)), ARM.arm.anchor_angle, delta=0.1
        )

        # Independent check via the potential energy of all moving bodies.
        def height(angle, point):
            return point[0] * math.sin(angle) + point[2] * math.cos(angle)

        def energy(up, fore):
            origins = {"turret": 0.0}
            total = 0.0
            for h in hinges:
                if h.parent == "base" or h.closes:
                    continue
                parent = up if h.parent == "upper_arm" else fore
                angle = (
                    up
                    if h.child == "upper_arm" or h.parent == "elbow_flex_crank"
                    else fore
                )
                origins[h.child] = origins[h.parent] + (
                    0 if h.parent == "turret" else height(parent, h.at)
                )
                mass, com, _ = props[h.child]
                total += 9.81 * mass * (origins[h.child] + height(angle, com))
            return total

        for up, fore in ((0.0, -0.3), (0.4, -2.6), (1.2, -0.7)):
            d = 1e-5
            self.assertAlmostEqual(
                (energy(up + d, fore) - energy(up - d, fore)) / (2 * d),
                lift * math.cos(up),
                delta=0.005,
            )
            self.assertAlmostEqual(
                (energy(up, fore + d) - energy(up, fore - d)) / (2 * d),
                x * math.cos(fore) - z * math.sin(fore),
                delta=0.005,
            )
