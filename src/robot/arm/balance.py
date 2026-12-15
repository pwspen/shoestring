"""Two independently adjustable spring routes in the turret's XZ plane.

Coordinates are relative to the shoulder. The spring and pulley travel
together, so only the tangent and wrap change the spring's length.
"""

import math
from dataclasses import dataclass

from robot.arm import catalog, hubs
from robot.arm.spec import Arm, Balance, SpecError, Spring


@dataclass(frozen=True, slots=True)
class Pull:
    x: float
    z: float
    tangent: float  # angle of contact radius, measured from +x
    length: float  # spring eye to eye
    tension: float
    torque: float
    thrust: float
    screw_torque: float


@dataclass
class Slide:
    spring: Spring
    frame: Balance
    drive: catalog.Adjuster
    radius: float
    phase: float
    limits: tuple[float, float]
    height: float
    target: float

    @property
    def speed(self) -> float:
        return self.drive.lead * self.frame.rpm / 60

    def command(self, height: float) -> None:
        if not math.isfinite(height):
            raise ValueError("balance height must be finite")
        self.target = min(max(height, self.limits[0]), self.limits[1])

    def advance(self, dt: float) -> None:
        travel = dt * self.speed
        self.height += max(-travel, min(travel, self.target - self.height))

    def pull(self, angle: float) -> Pull:
        """Frictionless pulley. Force acts along the incoming cable tangent."""
        b, s = self.frame, self.spring
        x = self.radius * math.cos(angle + self.phase)
        z = self.radius * math.sin(angle + self.phase)
        r = b.pulley
        dx, dz = x + r, self.height - z
        distance = math.hypot(dx, dz)
        beta = math.atan2(dx, dz) - math.asin(r / distance)
        straight = math.sqrt(distance**2 - r**2)
        run = straight + r * (math.pi / 2 - beta) + b.tail - r
        length = run - s.cable
        tension = (
            0.0 if length < s.free else max(0.0, s.initial + s.rate * (length - s.free))
        )
        fx, fz = -tension * math.sin(beta), tension * math.cos(beta)
        # The spring tail and the rearward pulley force cancel on the carriage.
        thrust = fz + b.carriage_mass * 9.81
        torque = thrust * self.drive.lead / (math.tau * self.drive.efficiency)
        return Pull(
            x, z, beta, max(length, s.free), tension, x * fz - z * fx, thrust, torque
        )


def slides(arm: Arm) -> tuple[Slide, Slide]:
    mount, drive = hubs.balance_mount(arm), catalog.load().adjuster
    b, g = arm.balance, arm.arm

    def make(s: Spring, radius: float, phase: float) -> Slide:
        low = max(mount.travel[0], s.minimum)
        high = min(mount.travel[1], s.maximum)
        if not radius + b.pulley < low <= g.post <= high:
            raise SpecError("balance datum or pulley outside usable travel")
        if (
            min(drive.lead, drive.efficiency, b.rpm, s.rate, s.free, s.cable, b.pulley)
            <= 0
        ):
            raise SpecError("invalid balance drive or spring")
        return Slide(s, b, drive, radius, phase, (low, high), g.post, g.post)

    return make(b.lift, b.lift_eye, 0), make(
        b.crank, g.anchor, math.radians(g.anchor_angle)
    )
