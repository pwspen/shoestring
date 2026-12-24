"""Frictionless S bends in the radial/vertical plane. All radii at cord centre."""

from dataclasses import dataclass
from math import asin, atan2, hypot, sin, sqrt

import numpy as np

from robot.arm.wrist_rig.base import EYE

MID = 65
SPAN = 27
PITCH = 11
FIXED = EYE + PITCH
HOME = 80
STROKE = 6
SEAT = 33
SHOE = HOME - 26


@dataclass(frozen=True)
class Spring:
    # Trial envelope only. Replace with measured stock and usable compression.
    free: float = 22
    rate: float = 1.5
    solid: float = 7
    outer: float = 13
    wire: float = 1

    def check(self):
        if not (0 < self.solid < installed(STROKE) and self.free > installed(0)):
            raise ValueError("Check spring preload and solid height")
        if not (
            self.rate > 0
            and self.wire > 0
            and 10.4 <= self.outer - 2 * self.wire
            and self.outer <= 15
        ):
            raise ValueError("Check spring rate and clearance to seats and cheeks")


def installed(travel):
    return SHOE - SEAT - travel


def angle(travel):
    # Internal common tangent. Its normal projects the axle separation onto 2R.
    dx = HOME - travel - FIXED
    return atan2(dx, SPAN) + asin(2 * PITCH / hypot(dx, SPAN))


def length(travel):
    """Variable part of the tendon length, from first to last contact."""
    dx = HOME - travel - FIXED
    return 2 * sqrt(dx**2 + SPAN**2 - (2 * PITCH) ** 2) + 4 * PITCH * angle(travel)


def calibration(travel, spring):
    force = spring.rate * (spring.free - installed(travel))
    ratio = 2 * sin(angle(travel))
    return (
        travel,
        installed(travel),
        force,
        ratio,
        force / ratio,
        length(0) - length(travel),
    )


def path(travel):
    """Include true contacts and both vertical tails, from eye to test piece."""
    a = angle(travel)

    def arc(x, z, start, stop, side):
        t = np.linspace(start, stop, 33)
        return np.column_stack((x + side * PITCH * np.cos(t), z + PITCH * np.sin(t)))

    return np.vstack(
        (
            (EYE, 7),
            arc(FIXED, MID - SPAN, 0, a, -1),
            arc(HOME - travel, MID, -a, a, 1),
            arc(FIXED, MID + SPAN, -a, 0, -1),
            (EYE, 112),
        )
    )
