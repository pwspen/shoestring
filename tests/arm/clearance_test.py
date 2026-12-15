import math
import unittest
from dataclasses import replace

from robot.arm import catalog, clearance, hubs, parts, spec

ARM = spec.load()


def with_drive(**changes):
    joints = tuple(
        replace(j, drive=replace(j.drive, **changes)) if j.drive else j
        for j in ARM.joints
    )
    return replace(ARM, joints=joints)


class LinkageTest(unittest.TestCase):
    def test_full_fold_and_roll_envelope(self):
        self.assertEqual(ARM.joints[ARM.index["elbow_flex"]].range, (15, 175))
        gaps = clearance.sweep(ARM)
        for pair, gap in gaps.items():
            self.assertGreater(gap, 1.0, pair)
        self.assertGreater(gaps["servo to upper arm"], 3)
        self.assertGreater(gaps["rod to elbow pin"], 2)
        self.assertGreater(gaps["bridge to lift"], 7)
        self.assertGreater(gaps["rod to clamp"], 6)
        self.assertGreater(gaps["A pin to clamp"], 10)
        # The larger one-piece sleeve now sets the clamp envelope.
        self.assertAlmostEqual(gaps["bridge to clamp"], 14.27, places=2)

    def test_fork_ties_clear_core_and_passing_rod(self):
        gaps = clearance.sweep(ARM)
        self.assertAlmostEqual(gaps["fork sleeve to core"], 1.03125)
        self.assertGreater(gaps["fork sleeve to upper arm"], 13)
        self.assertAlmostEqual(gaps["rod to opposite pins"], 1.23125)
        # The A nut clears, but the untrimmed tip would hit the negative B rod.
        long = with_drive(fork_bolts=(0.110, 0.155))
        self.assertAlmostEqual(clearance.sweep(long)["rod to opposite pins"], -1.76875)

        short = with_drive(fork_bolts=(0.106, 0.155))
        with self.assertRaisesRegex(spec.SpecError, "locknut"):
            parts.assembly(short, closed=True)

    def test_fork_window_web(self):
        # Check the tangent lines of the convex outline and the finished seat.
        bearing = catalog.load().bearings["688"]
        for tapped in (False, True):
            ear = hubs.fork_sheet(ARM, hubs.layout(ARM), tapped=tapped)
            window = next(h for h in ear.holes if h.kind == "plain")
            x, z = window.at
            radius = window.diameter / 2
            self.assertAlmostEqual(
                math.hypot(x, z) - radius - bearing.outer / 2, 0.0085
            )
            for h in ear.holes:
                if h != window:
                    self.assertGreater(
                        math.dist(h.at, window.at) - radius - h.diameter / 2,
                        ear.thickness,
                    )
            for segment in ear.segments():
                if segment[0] == "line":
                    _, a, b = segment
                    distance = (
                        (b[0] - a[0]) * (z - a[1]) - (b[1] - a[1]) * (x - a[0])
                    ) / math.dist(a, b)
                    self.assertGreater(distance - radius, ear.thickness)

    def test_axle_envelope_includes_retention(self):
        gaps = clearance.sweep(ARM)
        self.assertAlmostEqual(gaps["fork to fixed ear"], 1.6)
        self.assertAlmostEqual(gaps["rod to elbow pin"], 2.38125)
        self.assertGreater(gaps["fork to elbow clamp"], 7)
        long = replace(ARM, arm=replace(ARM.arm, elbow_span=0.0787))
        self.assertLess(clearance.sweep(long)["rod to elbow pin"], 0)
        short = replace(ARM, arm=replace(ARM.arm, elbow_span=0.066))
        with self.assertRaisesRegex(spec.SpecError, "retainers"):
            hubs.layout(short)

    def test_inner_eye_limits_turret_height(self):
        gaps = clearance.sweep(ARM, lift=120)
        self.assertAlmostEqual(gaps["bridge to base"], 15.987)
        self.assertAlmostEqual(gaps["A eye to base"], 1.48, places=2)
        self.assertAlmostEqual(
            gaps["A eye to base"], gaps["rod to turret base at 120° lift"]
        )

    def test_fold_requires_shoulder_clearance(self):
        # Removing the stop reintroduces the known full-fold contacts.
        unrestricted = with_drive(crank_min=-235)
        low = clearance.sweep(unrestricted, lift=36)
        self.assertLess(low["forearm to pan at 36° lift"], 0)
        self.assertLess(low["forearm to turret base at 36° lift"], 0)
        down = clearance.sweep(unrestricted, lift=-20)
        self.assertLess(down["rod to turret base at -20° lift"], 0)
        self.assertLess(down["B pin to turret side"], 0)
        for lift in (-20, 36, 120):
            self.assertGreater(min(clearance.sweep(ARM, lift=lift).values()), 0)

    def test_full_fold_yoke_tip_passes_outside_pan(self):
        # At 67° lift the crank stop first allows 175° flexion. Bound
        # the tip at every roll by its radius about the wrist centre.
        lift, elevation = math.radians(67), math.radians(-108)
        wrist_x = (
            510 * math.cos(lift)
            + 573.6 * math.cos(elevation)
            - 60 * math.sin(elevation)
        )
        gap = wrist_x - math.hypot(25.4, 14) - 48.5
        self.assertAlmostEqual(gap, 1.58, places=2)
        self.assertAlmostEqual(
            clearance.sweep(ARM, lift=67)["forearm to pan at 67° lift"], gap
        )

    def test_lowered_upper_arm_meets_the_pan_and_base(self):
        # The spec's -60° lift predates this check: the tube hits the pan
        # motor housing first, then the base plate. Both clear by -47°.
        low = clearance.sweep(ARM, lift=-60)
        self.assertLess(low["upper arm to pan at -60° lift"], -15)
        self.assertLess(low["upper arm to turret base at -60° lift"], -10)
        clear = clearance.sweep(ARM, lift=-47)
        self.assertGreater(clear["upper arm to pan at -47° lift"], 2)
        self.assertGreater(clear["upper arm to turret base at -47° lift"], 3)

    def test_b_hardware_clears_both_mounts(self):
        gaps = clearance.sweep(ARM)
        bodies, _ = parts.assembly(ARM, closed=True)
        L = hubs.layout(ARM)
        eye = catalog.load().rod_ends["pos6"]
        half = eye.ball_width / 2
        pin_gaps = []
        for sign, label in ((-1, "side-"), (1, "side+")):
            side = next(s for s in bodies["turret"] if s.name == label)
            inner = sign * side.at[1] - side.size[1] / 2
            outer = inner + side.size[1]
            # The outer eye straddles the plate; only its radius keeps it clear.
            self.assertLess(abs(L.outer_rod_y) - half, inner)
            self.assertGreater(abs(L.outer_rod_y) + half, outer)
            # The head-side shim starts just outside the plate's outer face.
            shim = next(
                s for s in bodies["elbow_flex_crank"] if s.name == f"pin1_{sign}_shim1"
            )
            axial = sign * (shim.at[1] - side.at[1]) - (side.size[1] + shim.size[2]) / 2
            radial = ARM.drive.crank - L.side_half - shim.size[0]
            self.assertAlmostEqual(axial * 1000, 0.55 if sign < 0 else 0.60)
            self.assertAlmostEqual(radial * 1000, 4.8)
            pin_gaps.append(1000 * math.hypot(axial, radial))
        self.assertAlmostEqual(gaps["B pin to turret side"], min(pin_gaps))
        self.assertAlmostEqual(
            gaps["B eye to turret side"],
            1000 * (ARM.drive.crank - L.side_half - eye.housing_outer / 2),
        )
        self.assertAlmostEqual(gaps["B eye to turret side"], 1.8)
        self.assertAlmostEqual(gaps["B end to motor and screws"], 5.75)
        self.assertGreater(gaps["B rod to turret side"], 2.8)
        self.assertGreater(gaps["bridge to shoulder mounts"], 4)

    def test_extending_crank_travel_runs_the_eye_into_the_neck(self):
        # B points 46° down. Its outer eye is beside the straight leg.
        gaps = clearance.sweep(with_drive(crank_min=-116))
        radial = 63.5 * math.cos(math.radians(46)) - 38 - 9
        self.assertAlmostEqual(gaps["B eye to turret side"], radial)
        self.assertLess(gaps["B eye to turret side"], 0)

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
        for plate in (hubs.crank_sheet, hubs.ring_sheet):
            holes = {hole.at for hole in plate(ARM, layout).holes if hole.kind == "tap"}
            self.assertEqual(holes, set(ARM.drive.pins))
        for tapped in (False, True):
            sheet = hubs.fork_sheet(ARM, layout, tapped=tapped)
            holes = [h for h in sheet.holes if h.at in ARM.drive.pins]
            self.assertEqual(len(holes), 2)
            for hole in holes:
                self.assertEqual(hole.kind, "clearance")
                self.assertAlmostEqual(
                    hole.diameter, catalog.load().bolts["m6"].clearance
                )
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
        # The ribbed hand shifts the ideal phase slightly ahead of the
        # existing crank eye. Keep track of the residual with that eye.
        phase = math.degrees(math.atan2(z, x))
        self.assertAlmostEqual(phase - ARM.arm.anchor_angle, 0.14, delta=0.01)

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
