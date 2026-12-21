"""One supervised sequence of absolute output phases, in millidegrees."""

from robot.dashboard.motor_policy import TICKS_MS, TICKS_S

TURN = 360000  # gearbox output millidegrees


def wrap(angle):
    return (angle + TURN // 2) % TURN - TURN // 2


# Offsets from the fitted upright. Positive is left viewed along the
# positive rotation axis from its tip. Reverse the sweep to reverse the order.
STEP = TURN // 4


class SnapCycle:
    """Observe every sample, advance only on a fresh browser hold."""

    def __init__(self, config, direction, dwell_ms, policy):
        self.policy = policy
        self.direction = direction
        self.phases = [
            wrap(config["goal"] + direction * a) for a in range(0, TURN, STEP)
        ]
        self.speed = config["mrpm"]
        self.dwell = dwell_ms * TICKS_MS
        self.index = 0
        self.start = self.still = None
        self.timeout = 0

    @property
    def target(self):
        return self.phases[self.index]

    def observe(self, sample):
        """Require consecutive settled reports. A missed waypoint ends the run."""
        error = abs(wrap(self.target - sample.position))
        if self.start is None:
            self.start = sample.tick
            transit = TICKS_S * error / (6 * self.speed)
            self.timeout = (
                self.dwell
                + self.policy["settle_ms"] * TICKS_MS
                + round(transit * self.policy["transit_multiplier"])
            )
        if (
            error > self.policy["position_tolerance_deg"] * 1000
            or abs(sample.speed) > self.policy["speed_tolerance_rpm"] * 1000
        ):
            self.still = None
        elif self.still is None:
            self.still = sample.tick
        return (sample.tick - self.start) % 2**32 < self.timeout

    def command(self, stamp):
        if (
            self.still is not None
            and self.dwell <= (stamp - self.still) % 2**32 < 2**31
        ):
            self.index = (self.index + 1) % len(self.phases)
            self.start = self.still = None
        return self.target

    def status(self):
        return {
            "index": (self.index * self.direction) % len(self.phases),
            "target": self.target,
            "settled": self.still is not None,
        }
