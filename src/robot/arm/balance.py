"""Two independently adjustable spring routes in the turret's XZ plane.

Coordinates are relative to the shoulder. The slide carries the front
pulley. A fixed rear pulley turns the cable down to a plate-mounted spring.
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
    transfer: float  # angle of the common tangent normal from +x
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
    bottom: float  # fixed lower eye above shoulder (signed)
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

    def mast_moment(self, pull: Pull) -> float:
        """Static bending moment at the foot from both return strands."""
        b = self.frame
        height = b.return_height - self.bottom + b.eye_height
        reach = b.pulley + b.support_gap
        return pull.tension * (
            height * math.sin(pull.transfer) + reach * (1 + math.cos(pull.transfer))
        )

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
        # Equal pitch radii give an external tangent parallel to the line
        # of centres. The two wraps add to (alpha-beta) + (pi-alpha).
        back = b.spring_back - 2 * r
        rise = b.return_height - self.height
        alpha = math.atan2(back, rise)
        run = (
            straight
            + r * (math.pi - beta)
            + math.hypot(back, rise)
            + b.return_height
            - self.bottom
        )
        length = run - s.cable
        tension = (
            0.0 if length < s.free else max(0.0, s.initial + s.rate * (length - s.free))
        )
        fx, fz = -tension * math.sin(beta), tension * math.cos(beta)
        # Only the two strands at the front sheave pull on the carriage.
        # The rising strand to the fixed return helps support the load.
        thrust = fz - tension * math.cos(alpha) + b.carriage_mass * 9.81
        torque = thrust * self.drive.lead / (math.tau * self.drive.efficiency)
        return Pull(
            x,
            z,
            beta,
            alpha,
            max(length, s.free),
            tension,
            x * fz - z * fx,
            thrust,
            torque,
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
        slide = Slide(
            s, b, drive, radius, phase, mount.spring_bottom, (low, high), g.post, g.post
        )
        # The incoming tangent is steepest at the common tangent to the
        # orbit and front pulley. Check that the line still wraps there.
        alpha = math.atan2(b.spring_back - 2 * b.pulley, b.return_height - low)
        if (
            b.spring_back <= 2 * b.pulley
            or low * math.sin(alpha) + b.pulley * (1 - math.cos(alpha)) <= radius
        ):
            raise SpecError("cable loses contact with the moving pulley")
        return slide

    return make(b.lift, b.lift_eye, 0), make(
        b.crank, g.anchor, math.radians(g.anchor_angle)
    )
