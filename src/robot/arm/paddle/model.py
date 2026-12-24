"""Prescribed constant-curvature bends. X runs along the open finger, -Y curls."""

from dataclasses import dataclass
from math import cos, pi, radians, sin

import numpy as np
from scipy.optimize import brentq

from robot.arm import tool
from robot.arm.spec import SpecError

X, Y, Z = np.eye(3)


def turn(angle):
    c, s = cos(angle), sin(angle)
    return np.array(((c, -s, 0), (s, c, 0), (0, 0, 1)))


def fan(angle):
    c, s = cos(angle), sin(angle)
    return np.array(((c, 0, -s), (0, 1, 0), (s, 0, c)))


@dataclass(frozen=True)
class Frame:
    origin: np.ndarray
    rotation: np.ndarray

    def at(self, xyz):
        return self.origin + self.rotation @ xyz

    def place(self, solid):
        return solid.transform(np.column_stack((self.rotation, self.origin)))

    def bend(self, start, length, angle, rotate):
        """End of a circular arc of length L. Sinc avoids a straight-pose singularity."""
        chord = length * np.sinc(angle / (2 * pi)) * rotate(angle / 2)[:, 0]
        return Frame(self.at(start * X + chord), self.rotation @ rotate(angle))


@dataclass(frozen=True)
class Pose:
    opening: float
    bend: float
    spread: float = 0
    other: float | None = None


class Study:
    def __init__(self, arm):
        self.arm = arm
        self.f, self.p = f, p = arm.fingers, arm.paddle
        self.face = tool.face(arm.tripod)
        self.pin = f.station + p.advance
        self.first = f.proximal - p.advance
        self.split_end = p.heel + p.lateral[0]
        self.start = self.first - p.flex[0] / 2
        self.lo, self.hi = map(radians, f.curl_range)
        self.spread = radians(p.spread)
        self.limit = radians(f.limit)
        self.fist = Pose(-radians(p.close[0]), radians(p.close[1]), self.spread)
        self.anchor_y = p.cup[1] + p.roll * (1 + sin(2 * np.arctan(p.rise / p.cup[1])))
        self.rail_z = f.lane + f.radius + arm.tripod.clearance + p.rail / 2
        if not (
            p.drum < p.heel < self.split_end <= p.shoulder <= self.start
            and p.flex[0] / 2 + f.radius < p.pad_start < f.distal
            and 0 < p.skin < f.radius
            and self.lo <= self.fist.opening < 0 < self.fist.bend <= self.limit
            and 0 < p.membrane < p.roll < p.rise
            and self.face + f.plate < p.seat < p.cup[0]
            and self.face + f.plate < p.cup[0] < p.cup[0] + p.rise < self.pin
        ):
            raise SpecError("paddle webs, hollow pad or palm do not fit")
        self.pinch = brentq(lambda b: self.tip(Pose(0, b))[1] - f.radius, 0, self.limit)

    def frames(self, pose, lane=0):
        # Build one side, then mirror across Y for the fork and Z for its lower tine.
        base = Frame(
            np.array([self.pin, self.f.offset, abs(lane) * self.f.lane]),
            turn(pose.opening),
        )
        yaw = pose.spread if lane else 0
        bend = pose.other if lane < 0 and pose.other is not None else pose.bend
        middle = base.bend(self.p.heel, self.p.lateral[0], yaw, fan)
        tip = middle.bend(self.start - self.split_end, self.p.flex[0], -bend, turn)
        mirror = np.diag([1, -1 if lane else 1, -1 if lane < 0 else 1])
        return tuple(
            Frame(mirror @ m.origin, mirror @ m.rotation) for m in (base, middle, tip)
        )

    def tip(self, pose, lane=0):
        return self.frames(pose, lane)[2].at(X * (self.f.distal - self.p.flex[0] / 2))

    def span(self):
        # Follow the cap material point tangent at pinch, as in grasp.tip.
        q = Pose(self.hi, 0)
        return 2 * (self.tip(q) - self.f.radius * turn(self.hi + self.pinch)[:, 1])[1]

    def wrap(self):
        """Two planar contacts per digit, straight dowel axis parallel to the pins."""
        p, f = self.p, self.f
        centre = (self.pin + p.wrap) * X
        radius = f.sample[1]

        def proximal(o):
            m = self.frames(Pose(o, 0))[1]
            return (
                np.linalg.norm(m.at((p.shoulder - self.split_end) * X) - centre)
                - radius
                - f.knuckle
            )

        opening = brentq(proximal, 0, self.hi)

        def distal(b):
            tip = self.frames(Pose(opening, b))[2]
            local = tip.rotation.T @ (centre - tip.origin)
            along = np.clip(local[0] + p.flex[0] / 2, p.pad_start, f.distal)
            return (
                np.linalg.norm(local - (along - p.flex[0] / 2) * X) - radius - f.radius
            )

        return Pose(opening, brentq(distal, 0, self.limit))

    def routed_limit(self):
        """The inside tendon bends more tightly than the neutral axis."""
        return min(
            self.limit, self.p.flex[0] / (self.arm.tripod.cord_bend + self.p.lever[0])
        )

    def poses(self):
        return {
            "open": Pose(self.hi, 0),
            "pinch": Pose(0, self.pinch),
            "wrap": self.wrap(),
            "spread": Pose(0, self.pinch, self.spread),
            "fist": self.fist,
            "blocked": Pose(
                0,
                self.pinch,
                self.spread,
                min(self.routed_limit(), self.pinch + radians(self.p.blocked)),
            ),
        }
