"""Symmetric free span with the taut cord seated on both flared lips (SI)."""

from math import cos, sin

import numpy as np

from robot.arm.finger import strap_cad as cad

A = (cad.LIP + cad.ROUND) / 1000
B = (cad.OFFSET + cad.BORE + cad.ROUND) / 1000
R = (cad.ROUND + cad.CORD) / 1000
BACK = (cad.SPOOL + 0.6) / 1000


def span(angle):
    return 2 * (A * cos(angle / 2) - B * sin(angle / 2))


def pull(angle):
    return 2 * A - span(angle) - R * angle


def arm(angle):
    return A * sin(angle / 2) + B * cos(angle / 2) - R


def path(angle):
    # Walk up the left guide, cross the common tangent and round the right.
    t = np.linspace(0, angle / 2, 25 if angle else 1)
    left = np.column_stack((-A + R * np.sin(t), -B + R * np.cos(t)))
    right = (
        left[::-1]
        * [-1, 1]
        @ np.array([[cos(angle), -sin(angle)], [sin(angle), cos(angle)]])
    )
    return np.vstack((left, right))


def extension(angle, length, rest):
    # Approximate engineering strain between barrel centres, excluding bending.
    return (length + BACK * angle) / rest - 1
