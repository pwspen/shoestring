"""A continuous take. The seam falls partway through the reach."""

from scipy.interpolate import CubicSpline

from robot.robots import hand_demo

LEADER = (0.32, 0.78, 0.0)  # metres, on the same surface
DURATION = 12
REACH = 3
RETURN = REACH + hand_demo.PERIOD
AXES = ("shoulder_pan", "shoulder_lift", "elbow_flex", "forearm_roll")


class Routine:
    """Callable simulator target in dashboard degrees, sampled at any time."""

    def __init__(self, ranges: dict[str, tuple[float, float]]):
        self.wide = {name + ".pos": ranges[name][1] for name in hand_demo.FINGERS}
        self.wide.update({name + ".pos": 0.0 for name in hand_demo.WRIST})
        self.wiggle = hand_demo.HandDemo(REACH, self.wide, ranges)
        self.exit = self.wide.copy()
        self.wiggle.apply(self.exit, RETURN)
        # Keep the elbow moving under the wrist circle. The first and last
        # knots share both velocity and acceleration across the loop.
        self.arm = CubicSpline(
            [0, 1.3, REACH, 4.0, 5.5, 7.0, RETURN, 9.25, 10.6, DURATION],
            [
                (-56, 69, 97, -25),
                (-29, 54, 68, 8),
                (-10, 21, 26, 12),
                (-8, 18, 24, 16),
                (-8, 23, 26, 25),
                (-10, 26, 26, 26),
                (-11, 21, 26, 10),
                (-25, 39, 58, -52),
                (-72, 58, 83, -60),
                (-56, 69, 97, -25),
            ],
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
        return pose
