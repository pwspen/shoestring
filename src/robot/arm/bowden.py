"""Constant-length service loops. Tangent arcs screen fit, not elastic equilibrium."""

import math
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from robot.arm.solid import Solid, with_mass
from robot.arm.spec import SpecError


def ports(t):
    return [
        (t.radius * math.sin(a), t.radius * math.cos(a))
        for a in (math.pi / 3, -math.pi / 3, math.pi)
    ]


def sockets(arm):
    t = arm.tripod
    for i, (y, z) in enumerate(ports(t)):
        centre = t.anchor + (t.plate + t.socket / 2)
        seat = Solid(
            f"wrist_socket{i}",
            "tube",
            (t.socket_od / 2, t.guide_id / 2, t.socket),
            (centre, y, z),
            "x",
            "petg",
            arm.materials["petg"].density,
        )
        # Moving cable only. Springs and couplers belong to the tool.
        extra = t.housing * t.housing_density / 2
        yield with_mass(seat, seat.mass + extra)


def rotation(pitch, side):
    s, c = math.sin(pitch), math.cos(pitch)
    u, v = math.sin(side), math.cos(side)
    return np.array(((c * v, -c * u, -s), (u, v, 0), (s * v, -s * u, c)))


def seats(t):
    radial = np.column_stack((np.zeros(3), ports(t)))
    radial *= 1 + t.socket_od / (2 * t.radius)
    return radial + [t.anchor + t.plate + t.socket / 2, 0, 0]


@dataclass(frozen=True)
class Loop:
    start: np.ndarray
    radial: np.ndarray
    launch: float
    first: np.ndarray
    junction: np.ndarray
    tangent: np.ndarray
    normal: np.ndarray
    radius: np.ndarray
    second: np.ndarray

    @property
    def outlet(self):
        return self.tangent * np.cos(self.second) + self.normal * np.sin(self.second)

    @property
    def bends(self):
        return np.minimum(self.launch, self.radius[:, 0])

    def paths(self, samples=65):
        def arc(start, tangent, normal, turn, radius, count):
            a = turn[:, None, :] * np.linspace(0, 1, count)[None, :, None]
            return start[:, None, :] + radius * (
                np.sin(a) * tangent[:, None, :] + (1 - np.cos(a)) * normal[:, None, :]
            )

        first = arc(
            self.start,
            np.tile([1.0, 0, 0], (3, 1)),
            self.radial,
            self.first,
            self.launch,
            samples // 2 + 1,
        )
        last = arc(
            self.junction,
            self.tangent,
            self.normal,
            self.second,
            self.radius[:, None, :],
            samples - samples // 2,
        )
        return np.concatenate((first[:, :-1], last), axis=1)


def loop(arm, pitch, side):
    return _loop(arm.tripod, arm.bank.exit_radius, pitch, side)


@lru_cache(maxsize=32)
def _loop(t, inlet, pitch, side):
    # The first arc starts parallel to the tube and stays in the port's
    # radial plane. Its exit tangent and the tool socket define a second
    # circle in space. Bisect the first angle to use exactly the cut length.
    x = np.array([1.0, 0, 0])
    radial = np.column_stack((np.zeros(3), ports(t))) / t.radius
    start = radial * inlet - (t.guide + t.fan - t.flange) * x
    end = seats(t) @ rotation(pitch, side).T
    r = t.launch_bend
    if r <= 0 or np.any(np.linalg.norm(end - start, axis=1) >= t.housing):
        raise SpecError("Bowden housing cannot span sockets")
    lo, hi = np.zeros((3, 1)), np.full((3, 1), math.pi * 0.85)
    for _ in range(26):
        a = (lo + hi) / 2
        v = x * np.cos(a) + radial * np.sin(a)
        middle = start + r * (x * np.sin(a) + radial * (1 - np.cos(a)))
        chord = end - middle
        distance = np.linalg.norm(chord, axis=1, keepdims=True)
        unit = chord / distance
        half = np.arccos(np.clip((unit * v).sum(axis=1, keepdims=True), -1, 1))
        length = r * a + distance / np.sinc(half / np.pi)
        lo, hi = (
            np.where(length < t.housing, a, lo),
            np.where(length < t.housing, hi, a),
        )
    if not np.allclose(length, t.housing, rtol=1e-6) or np.any(np.sin(half) < 1e-8):
        raise SpecError("no tangent Bowden loop at this cut length")
    normal = (unit - v * np.cos(half)) / np.sin(half)
    return Loop(
        start, radial, r, a, middle, v, normal, distance / (2 * np.sin(half)), 2 * half
    )


def routes(arm, pitch, side, samples=65):
    path = loop(arm, pitch, side)
    return path.paths(samples), path.bends
