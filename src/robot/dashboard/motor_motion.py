"""One supervised sequence of absolute output phases, in millidegrees."""

from robot.dashboard.motor_policy import TICKS_MS

TURN = 360000
STEP = TURN // 4


def wrap(angle):
    return (angle + TURN // 2) % TURN - TURN // 2


class SnapCycle:
    """Anchor deadlines to the first drive report. Only fresh holds advance."""

    def __init__(self, goal, direction, period_ms, tolerance_deg):
        self.direction = direction
        self.origin = goal
        self.period = period_ms * TICKS_MS
        self.tolerance = round(tolerance_deg * 1000)
        self.index = 0
        self.deadline = None

    @property
    def target(self):
        return wrap(self.origin + self.index * STEP)

    def observe(self, sample):
        """Stop on a missed beat, even if no browser hold arrives at that tick."""
        if self.deadline is None:
            self.deadline = (sample.tick + self.period) % 2**32
        late = (sample.tick - self.deadline) % 2**32
        if late < 2**31:
            if late >= self.period:
                return "Snap deadline missed"
            error = abs(wrap(self.target - sample.position))
            if error > self.tolerance:
                return f"Snap tracking error {error / 1000:.3f}° exceeds {self.tolerance / 1000:g}°"
        return None

    def command(self, stamp):
        if self.deadline is not None and (stamp - self.deadline) % 2**32 < self.period:
            self.index = (self.index + self.direction) % 4
            # Preserve the phase of the schedule despite USB and browser jitter.
            self.deadline = (self.deadline + self.period) % 2**32
        return self.target

    def status(self):
        return {
            "index": self.index,
            "target": self.target,
            "period_ms": self.period // TICKS_MS,
        }
