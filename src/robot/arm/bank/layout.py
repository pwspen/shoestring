"""One station. Local U is the shaft axis, V transverse, W along the rail.

Z runs from the roll joint to the rear PCB. The origin of the tilted
frame lies on the incoming tangent at the idler centre's Z station.
"""

import math
from dataclasses import dataclass, replace

import numpy as np

from robot.arm import catalog
from robot.arm.spec import Arm, SpecError


@dataclass(frozen=True)
class Layout:
    arm: Arm
    angle: float
    forward: bool
    pitch: float  # installed diameter, metres

    def __post_init__(self):
        b = self.arm.bank
        if (
            not b.pitch_range[0] <= self.pitch <= b.pitch_range[1]
            or not 0 < b.tilt[0] <= b.tilt[1] < 60
        ):
            raise SpecError("invalid pitch or tilt search")
        if not (
            b.pitch_range[0] >= 10 * self.arm.tendon.line
            and b.pull > 0
            and b.stroke > 0
            and b.count >= 3
            and 0 <= self.angle < 60
        ):
            raise SpecError(
                "check drum bend diameter (>=10 line diameters), stroke, pull, count and tilt"
            )
        if self.relaxed - self.stroke <= self.spring.solid * 1000:
            raise SpecError("spring reaches coil bind")
        if self.rail_diameter >= 1000 * (self.spring.outer - 2 * self.spring.wire):
            raise SpecError("spring does not clear the rail")

    @property
    def bank(self):
        return self.arm.bank

    @property
    def spring(self):
        return catalog.load().bank_spring

    @property
    def servo(self):
        return catalog.load().motors["sts3215"]

    @property
    def body(self):
        assert self.servo.body
        return tuple(d * 1000 for d in self.servo.body)

    @property
    def rail_diameter(self):
        return self.arm.drive.rod[0] * 1000

    @property
    def relaxed(self):
        return (self.spring.free - self.bank.preload_travel) * 1000

    @property
    def stroke(self):
        return self.bank.stroke * 1000

    @property
    def front_limit(self):
        return 0.0

    @property
    def retainer_radius(self):
        return self.envelope_radius

    @property
    def envelope_radius(self):
        return (self.bank.diameter / 2 - self.bank.radial_reserve) * 1000

    @property
    def radius(self):
        return self.pitch * 500

    def channel(self, index):
        return replace(self, pitch=self.bank.pitches[index])

    @property
    def axis_v(self):
        # Split the lateral takeoff shift evenly across the diameter range.
        return sum(self.bank.pitch_range) * 250

    @property
    def line(self):
        return self.arm.tendon.line * 1000

    @property
    def lead(self):
        return 1.15 * self.line

    @property
    def turns(self):
        # Leave the full pull available even after loading the spring.
        return (self.bank.pull + self.bank.stroke) / (math.pi * self.pitch)

    @property
    def walk(self):
        return self.lead * self.turns

    @property
    def width(self):
        return self.max_walk + 2 * self.line

    @property
    def max_walk(self):
        return (
            self.lead
            * (self.bank.pull + self.bank.stroke)
            / (math.pi * self.bank.pitch_range[0])
        )

    @property
    def face(self):
        return self.width / 2 + 2  # horn adapter allowance

    @property
    def u(self):
        return self.bank.rail_offset * 1000

    @property
    def v(self):
        return self.axis_v - self.body[1] / 2 - 10

    @property
    def idler(self):
        return self.bank.idler * 500

    @property
    def station(self):
        return self.bank.idler_station * 1000

    @property
    def exit(self):
        return self.bank.exit_radius * 1000

    @property
    def step(self):
        return 360 / self.bank.count

    @property
    def s(self):
        return math.sin(math.radians(self.angle))

    @property
    def c(self):
        return math.cos(math.radians(self.angle))

    @property
    def parallel(self):
        return self.angle == 0

    @property
    def flange_phase(self):
        return 0 if self.parallel else self.step / 3

    @property
    def origin(self):
        return self.exit + self.idler * (1 - 1 / self.c)

    def point(self, u, v, w):
        return (
            self.origin + self.c * u + self.s * w,
            v,
            self.station - self.s * u + self.c * w,
        )

    def along(self, u, z):
        return (z - self.station + self.s * u) / self.c

    def place(self, solid):
        return solid.rotate((0, self.angle, 0)).translate(
            (self.origin, 0, self.station)
        )

    @property
    def seat(self):
        return self.along(self.u, self.bank.seat * 1000)

    @property
    def rail_ends(self):
        return self.seat - 6, self.along(self.u, self.bank.rear_plate * 1000 - 1)

    @property
    def tie_seats(self):
        return self.along(self.u, 5.2), self.along(
            self.u, self.bank.rear_plate * 1000 + 1
        )

    def slider(self, travel):
        return self.seat + self.relaxed - travel

    def drum(self, travel):
        assert self.servo.shaft_from_end
        end = self.servo.shaft_from_end * 1000
        return (
            self.slider(travel)
            + self.bank.motor_setback * 1000
            + (end if self.forward else self.body[0] - end)
        )

    @property
    def tangent(self):
        return self.idler * self.s / self.c

    def contacts(self, travel, turns):
        """Simultaneous tangents in two perpendicular pulley planes.

        beta turns the drum contact in VW, delta turns the idler contact
        in UW. Each projected span must be normal to its contact radius.
        """
        g = (turns - self.turns / 2) * self.lead
        span = self.drum(travel) - self.tangent
        delta = 0.0
        for _ in range(8):
            h = span - self.idler * math.sin(delta)
            beta = math.atan2(self.axis_v, h) - math.asin(
                self.radius / math.hypot(self.axis_v, h)
            )
            h = span + self.radius * math.sin(beta)
            delta = math.atan2(g - self.idler, h) + math.asin(
                self.idler / math.hypot(g - self.idler, h)
            )
        start = (
            g,
            self.axis_v - self.radius * math.cos(beta),
            self.drum(travel) + self.radius * math.sin(beta),
        )
        touch = (
            self.idler * (1 - math.cos(delta)),
            0,
            self.tangent + self.idler * math.sin(delta),
        )
        return start, touch, beta, delta

    def approach(self, travel, turns):
        start, touch, _, _ = self.contacts(travel, turns)
        u, v, w = np.subtract(start, touch)
        return math.degrees(math.atan2(u, math.hypot(v, w))), math.degrees(
            math.atan2(v, math.hypot(u, w))
        )

    @property
    def stalk(self):
        return self.u - 16

    @property
    def wire(self):
        return self.u - 10, self.v + 6.2

    def magnet(self, travel):
        return self.along(self.stalk, self.bank.pcb * 1000) + self.stroke / 2 - travel

    def path(self, travel, turns):
        start, _, _, delta = self.contacts(travel, turns)
        arc = [
            (
                self.exit + self.idler * (1 - math.cos(a)),
                0,
                self.station + self.idler * math.sin(a),
            )
            for a in np.linspace(math.radians(self.angle) + delta, 0, 15)
        ]
        return [self.point(*start), *arc, (self.exit, 0, 0)]
