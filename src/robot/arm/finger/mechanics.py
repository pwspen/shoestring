"""Symmetric bench finger. Local +X along the link, +Y toward the object."""

from dataclasses import dataclass
from math import acos, atan2, cos, pi, radians, sin, tau

import numpy as np

from robot.arm.spec import Arm, SpecError


@dataclass(frozen=True)
class Spring:
    count: int
    wire: float
    mean: float
    turns: float
    rate: float
    preload: float
    stroke: float

    def wound(self, rotation):
        return self.turns + (self.preload / self.rate + rotation) / tau

    def diameter(self, rotation):
        # Conserve circumferential wire length, neglect pitch and end effects.
        return self.mean * self.turns / self.wound(rotation)

    @property
    def pack(self):
        return self.wire * (1 + self.wound(self.stroke))

    @property
    def stress(self):
        index = self.diameter(self.stroke) / self.wire
        correction = (4 * index**2 - index - 1) / (4 * index * (index - 1))
        return (
            correction
            * 32
            * (self.preload + self.rate * self.stroke)
            / (self.count * pi * self.wire**3)
        )


def spring(arm: Arm, distal, count, pair=False, original=False):
    f, t = arm.fingers, arm.finger_trial
    rate = f.gradient * f.knuckle
    if distal:
        rate *= f.curl_range[1] / f.bend
    stroke = radians(f.limit if distal else f.curl_range[1] - f.curl_range[0])
    mean = f.coil if original else t.mean
    wire = f.wire if original else (t.single if count == 1 else t.paired)[int(distal)]
    turns = f.modulus * wire**4 * count / (64 * mean * rate)
    return Spring(
        count,
        wire,
        mean,
        turns,
        rate,
        f.knuckle * (f.pair_preload if pair else f.preload),
        stroke,
    )


def rotation(q):
    return np.array([[cos(q), -sin(q)], [sin(q), cos(q)]])


def polar(r, angle):
    return r * np.array([cos(angle), sin(angle)])


def arc(at, r, start, end):
    angles = np.linspace(start, end, max(3, 1 + int(abs(end - start) * 64)))
    return at + r * np.column_stack((np.cos(angles), np.sin(angles)))


class Route:
    """Two reverse saddles force positive wrap even when a hinge is blocked."""

    def __init__(self, arm):
        self.arm = arm
        f, t = arm.fingers, arm.finger_trial
        self.r = f.knuckle
        self.x, self.y = t.guide
        self.height = self.y - self.r
        self.first = radians(-f.curl_range[1])
        self.last = radians(-f.curl_range[0])
        self.limit = radians(f.limit)
        span = np.hypot(self.x, self.y)
        if span <= 2 * self.r or t.lane <= arm.tendon.line:
            raise SpecError("no internal tangent or insufficient tendon lane")
        # x sin(a) + y cos(a) = 2r, choose forward-going tangent.
        self.alpha = atan2(self.x, self.y) - acos(2 * self.r / span)
        if (
            2 * self.alpha <= max(self.last, self.limit)
            or self.r < arm.tripod.cord_bend
        ):
            raise SpecError("tendon lifts off or violates bend limit")
        self.lead = np.sqrt(span**2 - 4 * self.r**2)
        self.anchor = f.distal - t.anchor
        self.base = -f.proximal / 2
        if min(-self.base, self.anchor) <= self.x + self.r:
            raise SpecError("saddles reach the end fittings")

    def joint(self, q):
        a, r = self.alpha, self.r
        return np.vstack(
            (
                arc((-self.x, self.y), r, -pi / 2, -pi / 2 + a),
                arc((0, 0), r, pi / 2 + a, pi / 2 - a + q),
                arc((self.x, self.y), r, -pi / 2 - a, -pi / 2) @ rotation(q).T,
            )
        )

    def path(self, q, b):
        f = self.arm.fingers
        distal = np.vstack((self.joint(b), rotation(b) @ [self.anchor, self.height]))
        return np.vstack(
            (
                [self.base, self.height],
                self.joint(q),
                (distal + [f.proximal, 0]) @ rotation(q).T,
            )
        )

    def wrap(self, q, b):
        return 8 * self.alpha - q - b

    def length(self, q, b):
        return (
            self.arm.fingers.proximal
            + self.anchor
            - self.base
            - 4 * self.x
            + 4 * self.lead
            + self.r * self.wrap(q, b)
        )
