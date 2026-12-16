"""Quasi-static eccentric sensor. SI, clockwise from level, equal strand loads."""

import itertools
import math
from dataclasses import dataclass

from robot.arm import catalog, spec
from robot.arm.catalog import SensorSpring
from robot.arm.spec import SpecError, Tendon


@dataclass(frozen=True)
class Reading:
    angle: float
    tension: float
    released: float
    spring_length: float
    gain: float  # line released per unit of downward follower travel


@dataclass(frozen=True)
class Sensor:
    design: Tendon
    spring: SensorSpring

    def __post_init__(self):
        d, s = self.design, self.spring
        if not (
            0 < d.stroke < 2 * d.offset
            and 0 < d.line < d.pitch
            and d.counts > 0
            and d.preload > 0
            and s.rate > 0
        ):
            raise SpecError("invalid eccentric stroke, line, spring or encoder")
        if self.relaxed - d.stroke <= s.solid:
            raise SpecError("spring reaches solid height before the stop")
        walk = d.offset * (1 - math.cos(self.limit))
        if d.span / 2 - walk <= d.pitch or d.stroke / 2 >= d.pitch:
            raise SpecError("guides overlap or tendon loses contact")

    @property
    def limit(self):
        return math.asin(self.design.stroke / (2 * self.design.offset))

    @property
    def relaxed(self):
        return self.spring.free - self.design.preload / self.spring.rate

    def _path(self, angle: float) -> tuple[float, float]:
        """Variable line length and its negative vertical derivative.

        Each internal tangent crosses between two pitch circles. Each side
        contributes a straight span and a wrap on BOTH wheels. The return
        directions outside the fixed guides are parallel to the guide baseline.
        """
        d = self.design
        down = d.offset * math.sin(angle)
        shift = d.offset * (math.cos(angle) - 1)
        length = gain = 0.0
        for side in (1, -1):
            run = d.span / 2 + side * shift
            distance = math.hypot(run, down)
            slope = math.asin(d.pitch / distance) - math.atan2(down, run)
            length += math.sqrt(distance**2 - d.pitch**2) + d.pitch * slope
            # The axle moves sideways as well as down.
            gain += math.sin(slope) + side * math.tan(angle) * math.cos(slope)
        return length, gain

    def read(self, angle: float) -> Reading:
        if abs(angle) > self.limit + 1e-12:
            raise ValueError("outside the sensor stops")
        d = self.design
        travel = d.stroke / 2 + d.offset * math.sin(angle)
        length, gain = self._path(angle)
        if gain <= 0:
            raise SpecError("tendon cannot oppose the spring")
        return Reading(
            angle,
            (d.preload + self.spring.rate * travel) / gain,
            self._path(-self.limit)[0] - length,
            self.relaxed - travel,
            gain,
        )

    def sweep(self, intervals: int = 120) -> list[Reading]:
        samples = [
            self.read(self.limit * (2 * i / intervals - 1))
            for i in range(intervals + 1)
        ]
        if any(a.tension >= b.tension for a, b in itertools.pairwise(samples)):
            raise SpecError("ambiguous force calibration")
        return samples


def sensor() -> Sensor:
    return Sensor(spec.load().tendon, catalog.load().sensor_spring)
