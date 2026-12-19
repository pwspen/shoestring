"""Drums and shared plate dimensions in the Standard forearm, mm."""

import math
from dataclasses import dataclass, replace

from robot.arm import catalog
from robot.arm.spec import Arm, SpecError


@dataclass(frozen=True)
class Layout:
    arm: Arm
    pitch: float

    def __post_init__(self):
        b = self.bank
        low, high = b.pitch_range
        if not self.arm.hollow or b.count != 6:
            raise SpecError("Standard arm needs six stations on a hollow roll joint")
        if low < 10 * self.arm.tendon.line or b.pull <= 0 or b.radial_reserve < 0:
            raise SpecError("check drum bend diameter, useful pull and radial reserve")
        for i, d in enumerate(b.pitches, 1):
            if not low <= d <= high:
                raise SpecError(f"station {i}: drum outside pitch range")

    @property
    def bank(self):
        return self.arm.bank

    @property
    def servo(self):
        return catalog.load().motors["sts3215"]

    @property
    def body(self):
        assert self.servo.body
        return tuple(d * 1000 for d in self.servo.body)

    @property
    def plate_top(self):
        return catalog.load().sheets[self.bank.mount.sheet].thickness * 1000

    @property
    def foot_head(self):
        return -1000 * self.bank.mount.clamp[2]

    @property
    def foot_screw(self):
        bolt = catalog.load().bolts["m3"]
        grip = (self.plate_top - self.foot_head) / 1000
        return 1000 * catalog.pick(bolt.lengths, grip + 2 * bolt.diameter)

    @property
    def radius(self):
        return self.pitch * 500

    def channel(self, index):
        return replace(self, pitch=self.bank.pitches[index])

    @property
    def spindle(self):
        return self.bank.guide.drum_radius * 1000

    @property
    def line(self):
        return self.arm.tendon.line * 1000

    @property
    def lead(self):
        return 1.15 * self.line

    @property
    def turns(self):
        # Leave the full pull available even after loading the spring.
        return (self.bank.pull + 2 * self.bank.guide.travel) / (math.pi * self.pitch)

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
            * (self.bank.pull + 2 * self.bank.guide.travel)
            / (math.pi * self.bank.pitch_range[0])
        )

    @property
    def face(self):
        c = self.bank.cradle
        return self.width / 2 + 1000 * (c.fit + c.wall + c.drum_gap)

    @property
    def idler(self):
        return self.bank.idler * 500

    @property
    def exit(self):
        return self.bank.exit_radius * 1000

    @property
    def step(self):
        return 360 / self.bank.count
