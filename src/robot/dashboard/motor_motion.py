"""One supervised sequence of absolute output phases, in millidegrees."""

TURN = 360000  # gearbox output millidegrees


def wrap(angle):
    return (angle + TURN // 2) % TURN - TURN // 2


# Offsets from the fitted upright. Positive is left viewed along the
# positive rotation axis from its tip. Reverse the sweep to reverse the order.
QUARTERS = (0, 90000, 180000, 270000)
TOLERANCE = 2000
MIN_TRAVEL = 90000 + TOLERANCE


class SnapCycle:
    """Observe every sample, advance only on a fresh browser hold."""

    def __init__(self, config, direction, dwell_ms):
        self.direction = direction
        self.phases = [wrap(config["goal"] + direction * a) for a in QUARTERS]
        self.speed = config["mrpm"]
        self.dwell = dwell_ms * 20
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
            # At least three seconds to settle plus twice the ideal transit.
            self.timeout = self.dwell + 60000 + 40000 * error // (6 * self.speed)
        if error > TOLERANCE or abs(sample.speed) > 500:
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
