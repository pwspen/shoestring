"""Virtual end cushions for simulation only. Joint angles here are radians, geometry is SI.

Each pair has one combined stiffness and damping. No tensile force on
release and no extra damping in the free travel. Solver limits are separate.
"""

import math
from dataclasses import dataclass

from robot.arm.spec import Arm, SpecError


@dataclass(frozen=True)
class Stop:
    inner: float
    radius: float
    stroke: float
    low: float
    high: float
    stiffness: float
    damping: float

    @property
    def travel(self) -> float:
        return math.asin(self.stroke / self.radius)

    @property
    def commands(self) -> tuple[float, float]:
        # The inner corner reaches the bumper before its centroid.
        angle = math.asin(self.stroke / self.inner)
        return math.ceil(math.degrees(self.low + angle)), math.floor(
            math.degrees(self.high - angle)
        ) if math.isfinite(self.high) else math.inf

    def torque(self, q: float, speed: float) -> float:
        for sign, gap in ((1, q - self.low), (-1, self.high - q)):
            if gap >= self.travel:
                continue
            angle = max(0.0, gap)
            lever = self.radius * math.cos(angle)
            compression = self.stroke - self.radius * math.sin(angle)
            return (
                sign
                * lever
                * (
                    self.stiffness * compression
                    + self.damping * max(0.0, -sign * speed * lever)
                )
            )
        return 0.0

    def impact(
        self, inertia: float, speed: float, driving_torque: float = 0
    ) -> tuple[float, float]:
        """J and mean N over the usable stroke, single coordinate only."""
        energy = inertia * speed**2 / 2 + abs(driving_torque) * self.travel
        return energy, energy / self.stroke


def cushions(arm: Arm) -> tuple[Stop, ...]:
    s = arm.stops
    start, end = s.hand_guide
    if not start < end:
        raise SpecError("hand guide requires increasing fold angles")
    limits = [
        arm.joints[arm.index[name]].range
        for name in ("shoulder_pan", "shoulder_lift", "elbow_flex")
    ]
    limits.append((arm.drive.crank_min, math.inf))
    out = []
    for (a, b), (lo, hi), pad in zip(
        (s.pan, s.lift, s.elbow, s.crank),
        limits,
        (s.pad, s.pad, s.elbow_pad, s.pad),
        strict=True,
    ):
        # Pad occupies the inner half of the face. Its centroid lies at 1/4.
        stroke = pad * s.compression
        if not (
            0 < stroke < a < b
            and 0 < s.compression < 1
            and s.stiffness > 0
            and s.damping >= 0
        ):
            raise SpecError("invalid stop geometry or bumper")
        stop = Stop(
            a,
            (3 * a + b) / 4,
            stroke,
            math.radians(lo),
            math.radians(hi),
            s.stiffness,
            s.damping,
        )
        if arm.split.enabled and len(out) == 2:
            split = arm.split
            a, w, _ = split.open_face
            b, v, _ = split.closed_face
            stroke = s.pad * s.compression
            stop = Landings(
                a - w / 2,
                a,
                stroke,
                stop.low,
                stop.high,
                s.stiffness,
                s.damping,
                b,
                b - v / 2,
                split.command,
            )
            if (
                math.degrees(math.asin(stroke / stop.inner)) >= stop.commands[0] - lo
                or math.degrees(math.asin(stroke / stop.closed_inner))
                >= hi - stop.commands[1]
            ):
                raise SpecError("bumper encroaches on commanded fold")
        if stop.commands[0] >= stop.commands[1]:
            raise SpecError("no free travel between stops")
        out.append(stop)
    if out[1].commands[0] - out[2].commands[0] < out[3].commands[0]:
        raise SpecError("elbow and crank stops conflict at minimum lift")
    return tuple(out)


@dataclass(frozen=True)
class Landings(Stop):
    """Independent contact levers on the two ends of the split elbow."""

    closed_radius: float
    closed_inner: float
    targets: tuple[float, float]

    @property
    def commands(self):
        return self.targets

    def torque(self, q, speed):
        if q < (self.low + self.high) / 2:
            return super().torque(q, speed)
        closed = Stop(
            self.closed_inner,
            self.closed_radius,
            self.stroke,
            self.low,
            self.high,
            self.stiffness,
            self.damping,
        )
        return closed.torque(q, speed)
