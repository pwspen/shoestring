"""A continuous take. The seam falls partway through the reach."""

import math

from scipy.interpolate import CubicSpline

from robot.robots import hand_demo

LEADER = (0.16, 0.39, 0.0)  # metres, on the same surface
# At this spacing the leader handle would sweep through the split arm's base.
LEADER_PAN_LIMIT = math.radians(25)
DURATION = 17
REACH = 3
RETURN = REACH + hand_demo.PERIOD
LOW, HIGH, LOWERED = 11.5, 13.2, 14.9
AXES = ("shoulder_pan", "shoulder_lift", "elbow_flex", "forearm_roll")


class Routine:
    """Callable simulator target in dashboard degrees, sampled at any time."""

    def __init__(self, ranges: dict[str, tuple[float, float]]):
        self.roll_range = ranges["forearm_roll"]
        self.wide = {
            name + ".pos": ranges[name][1]
            for name in hand_demo.FINGERS
            if name in ranges
        }
        self.wide.update({name + ".pos": 0.0 for name in hand_demo.WRIST})
        self.wiggle = hand_demo.HandDemo(REACH, self.wide, ranges)
        self.exit = self.wide.copy()
        self.wiggle.apply(self.exit, RETURN)
        # Keep the elbow moving under the wrist circle. The first and last
        # knots share both velocity and acceleration across the loop.
        # Time, pan, lift, fold and forearm roll. The roll reversals coincide
        # with clenching, splaying and the individual finger taps.
        poses = [
            (0, -56, 68, 93, -25),
            (1.3, -38, 52, 66, 4),
            (REACH, -22, 21, 26, -54),
            (4.1, -19, 19, 24, 58),
            (5.45, -20, 25, 26, -56),
            (6.8, -20, 27, 23, 52),
            (RETURN, -22, 22, 26, -46),
            (9.25, -68, 44, 66, 4),
            (10.8, -127, 23, 35, 37),
            (LOW, -137, 14, 23, 12),
            (HIGH, -137, 80, 44, -40),
            (LOWERED, -132, 16, 24, 35),
            (16, -84, 47, 70, 16),
            (DURATION, -56, 68, 93, -25),
        ]
        self.arm = CubicSpline(
            [t for t, *_ in poses],
            [angles for _, *angles in poses],
            bc_type="periodic",
        )

    def __call__(self, seconds: float) -> dict[str, float]:
        t = seconds % DURATION
        pose = self.wide.copy()
        if REACH <= t <= RETURN:
            self.wiggle.apply(pose, t)
        elif t > RETURN:
            blend = hand_demo.ease(min(1.0, (t - RETURN) / 1.25))
            for name in hand_demo.WRIST:
                pose[name + ".pos"] = self.exit[name + ".pos"] * (1 - blend)
        for name, angle in zip(AXES, self.arm(t), strict=True):
            pose[name + ".pos"] = float(angle)
        lo, hi = self.roll_range
        pose["forearm_roll.pos"] = max(lo, min(hi, pose["forearm_roll.pos"]))
        return pose
