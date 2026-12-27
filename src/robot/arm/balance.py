"""Two fixed or independently adjustable spring routes in the turret's XZ plane.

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
    run: float  # full cable path before subtracting the working line

    @property
    def return_load(self) -> float:
        """Resultant of the two tension vectors on the fixed return, N."""
        return 2 * self.tension * math.cos(self.transfer / 2)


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
    direct: bool = False
    engaged: bool = True
    rpm: float = 0.0
    limited: bool = False
    _duration: float = 0.0
    _impulse: float = 0.0
    _previous_effort: float = 0.0

    @property
    def fixed(self) -> bool:
        return self.limits[0] == self.limits[1]

    @property
    def speed(self) -> float:
        return (
            self.drive.lead * min(self.frame.rpm, self.drive.torque_curve[-1][0]) / 60
        )

    def command(self, height: float) -> None:
        if not math.isfinite(height):
            raise ValueError("balance height must be finite")
        self.target = min(max(height, self.limits[0]), self.limits[1])

    def trim(self, dt: float, angle: float, speed: float, effort: float) -> None:
        """Replace sustained motor effort in the positive elevation convention."""
        if self.fixed:
            return
        b = self.frame
        reversed_load = effort * self._previous_effort < 0
        self._previous_effort = effort
        if abs(speed) > b.trim_speed or abs(effort) <= b.trim_deadband or reversed_load:
            self._duration = self._impulse = 0.0
            self.command(self.height)
            return

        self._duration += dt
        self._impulse += effort * dt
        if self._duration < b.trim_window:
            return
        mean = self._impulse / self._duration
        self._duration = self._impulse = 0.0
        # Local sensitivity can reverse sign as the arm passes overhead.
        lo = max(self.limits[0], self.height - 0.0005)
        hi = min(self.limits[1], self.height + 0.0005)
        slope = (self.pull(angle, hi).torque - self.pull(angle, lo).torque) / (hi - lo)
        # Correct half the estimated error to allow for motion during sampling.
        self.command(
            self.height + (0.5 * mean / slope if abs(slope) >= b.trim_slope else 0)
        )

    def shaft_torque(self, pull: Pull) -> float:
        # Raising divides by efficiency. When lowering, only a fraction
        # of ideal torque is transmitted back through the screw.
        torque = pull.screw_torque
        if torque * (self.target - self.height) <= 0:
            return torque * self.drive.efficiency**2
        return torque

    def advance(self, dt: float, angle: float) -> None:
        """Quasi-static screw drive. Recheck load during long kinematic frames."""
        start = self.height
        self.limited = False
        remaining = dt
        while remaining > 0 and self.height != self.target:
            error = self.target - self.height
            torque = self.shaft_torque(self.pull(angle))
            speed = self.drive.lead * self.drive.max_rpm(abs(torque)) / 60
            self.limited |= speed < self.speed
            if speed == 0:
                break
            step = min(remaining, 0.01)
            travel = step * min(speed, self.speed)
            self.height = (
                self.target
                if abs(error) <= travel
                else self.height + math.copysign(travel, error)
            )
            remaining -= step
        self.rpm = (self.height - start) * 60 / (dt * self.drive.lead) if dt else 0.0

    def mast_moment(self, pull: Pull) -> float:
        """Static bending moment at the foot from both return strands."""
        b = self.frame
        height = b.return_height - self.bottom + b.eye_height
        reach = b.pulley + b.support_gap
        return pull.tension * (
            height * math.sin(pull.transfer) + reach * (1 + math.cos(pull.transfer))
        )

    def pull(self, angle: float, height: float | None = None) -> Pull:
        """Direct pin-to-pin pull or frictionless incoming cable tangent."""
        b, s = self.frame, self.spring
        height = self.height if height is None else height
        x = self.radius * math.cos(angle + self.phase)
        z = self.radius * math.sin(angle + self.phase)
        if self.direct:
            length = math.hypot(x, height - z)
            tension = (
                s.initial + s.rate * (length - s.free)
                if self.engaged and length >= s.free
                else 0.0
            )
            return Pull(
                x,
                z,
                0,
                math.pi,
                length,
                tension,
                tension * x * height / length,
                0,
                0,
                length,
            )
        r = b.pulley
        dx, dz = x + r, height - z
        distance = math.hypot(dx, dz)
        beta = math.atan2(dx, dz) - math.asin(r / distance)
        straight = math.sqrt(distance**2 - r**2)
        # Equal pitch radii give an external tangent parallel to the line
        # of centres. The two wraps add to (alpha-beta) + (pi-alpha).
        back = b.spring_back - 2 * r
        rise = b.return_height - height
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
            0.0
            if not self.engaged or length < s.free
            else max(0.0, s.initial + s.rate * (length - s.free))
        )
        fx, fz = -tension * math.sin(beta), tension * math.cos(beta)
        # Only the two strands at the front sheave pull on the carriage.
        # The rising strand to the fixed return helps support the load.
        thrust = (
            fz
            - tension * math.cos(alpha)
            + (0 if self.fixed else b.carriage_mass * 9.81)
        )
        torque = (
            0.0
            if self.fixed
            else thrust * self.drive.lead / (math.tau * self.drive.efficiency)
        )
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
            run,
        )


def slides(arm: Arm) -> tuple[Slide, Slide]:
    mount, drive = hubs.balance_mount(arm), catalog.load().adjuster
    b, g = arm.balance, arm.arm

    def make(s: Spring, radius: float, phase: float) -> Slide:
        fixed = arm.split.enabled
        if len(set(s.lanes)) < s.count:
            raise SpecError("twin coil lanes coincide")
        low, high = s.minimum, s.maximum
        if not fixed:
            low = max(mount.travel[0], low)
            high = min(mount.travel[1], high)
        post = s.minimum if fixed else g.post
        if not radius + b.pulley < low <= post <= high or (low == high) != fixed:
            raise SpecError("balance datum or pulley outside usable travel")
        if (
            min(
                drive.lead,
                drive.efficiency,
                b.rpm,
                b.trim_window,
                b.trim_speed,
                b.trim_deadband,
                b.trim_slope,
                s.rate,
                s.free,
                s.cable,
                b.pulley,
            )
            <= 0
        ):
            raise SpecError("invalid balance drive or spring")
        slide = Slide(
            s, b, drive, radius, phase, mount.spring_bottom, (low, high), post, post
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

    crank = make(b.crank, g.anchor, math.radians(g.anchor_angle))
    if arm.integrated:
        p = arm.trio.direct
        lane, post = p.lane / 1000, p.post / 1000
        pair = Spring(lane, post, post, p.part, 0, twins=(-lane,))
        crank.engaged = False
        return Slide(
            pair, b, drive, p.radius / 1000, 0, 0, (post, post), post, post, direct=True
        ), crank
    return make(b.lift, b.lift_eye, 0), crank


def cable_allowance(
    spring: Spring, low: Pull, high: Pull, *, free: float, initial: float, rate: float
) -> float:
    """Extra working line for a measured stiff spring, in metres.

    If a catalog maximum would be exceeded, trim back to nominal peak
    force. Otherwise preserve line length and available preload.
    `initial` and `rate` describe the whole group of parallel coils.
    """
    stock = spring.stock
    limit = min(spring.max_load, high.tension)
    if rate <= 0 or not 0 <= initial < limit or free <= 0:
        raise SpecError("invalid measured spring curve")
    peak = initial + rate * (high.length - free)
    if high.length <= stock.max_length and peak <= spring.max_load:
        longest = high.length
    else:
        longest = min(stock.max_length, free + (limit - initial) / rate)
    extra = max(0.0, high.length - longest)
    if low.tension <= 0 or low.length - extra <= free:
        raise SpecError("insufficient spring travel to maintain preload")
    return extra


def stock_ranges(arm: Arm):
    """Screen the installed springs over travel, independent of slide control.

    Cable run increases with height. Include both endpoints and the two
    vertical eye positions where the moment arm vanishes.
    """
    lift = arm.joints[arm.index["shoulder_lift"]].range
    crank = (
        arm.drive.crank_min,
        lift[1] - arm.joints[arm.index["elbow_flex"]].range[0],
    )
    for slide, limits in zip(slides(arm), (lift, crank), strict=True):
        lo, hi = map(math.radians, limits)
        angles = [lo, hi]
        for vertical in (-math.pi / 2, math.pi / 2):
            angle = vertical - slide.phase
            if lo < angle < hi:
                angles.append(angle)
        pulls = [slide.pull(q, h) for q in angles for h in slide.limits]
        yield (
            slide.spring,
            min(pulls, key=lambda p: p.length),
            max(pulls, key=lambda p: p.length),
        )
