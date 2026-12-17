"""Constant-length circular service loops between swivelling ferrules.

The arc bows outwards along the bisector of the two plate radii. A pose
defines an envelope, not the equilibrium of a real elastic housing.
"""

import math

import numpy as np

from robot.arm.solid import Solid, with_mass
from robot.arm.spec import SpecError


def ports(t):
    return [
        (t.radius * math.sin(a), t.radius * math.cos(a))
        for a in (math.pi, math.pi / 3, -math.pi / 3)
    ]


def sockets(arm, x, fore):
    t = arm.tripod
    for i, (y, z) in enumerate(ports(t)):
        centre = x + (-1 if fore else 1) * (t.plate + t.socket / 2)
        seat = Solid(
            f"wrist_socket{i}",
            "tube",
            (t.socket_od / 2, t.housing_od / 2, t.socket),
            (centre, y, z),
            "x",
            "petg",
            arm.materials["petg"].density,
        )
        # Split the moving cable mass equally between endpoints. Palm end
        # includes the spring and termination budget. No rigid arc in Newton.
        extra = t.housing * t.housing_density / 2 + (0 if fore else t.fittings_mass)
        yield with_mass(seat, seat.mass + extra)


def rotation(pitch, side):
    s, c = math.sin(pitch), math.cos(pitch)
    u, v = math.sin(side), math.cos(side)
    return np.array(((c * v, -c * u, -s), (u, v, 0), (s * v, -s * u, c)))


def routes(t, pitch, side, samples=49):
    R = rotation(pitch, side)
    radial = np.column_stack((np.zeros(3), ports(t)))
    radial *= 1 + t.socket_od / (2 * t.radius)
    offset = t.plate + t.socket / 2
    start = radial + [-t.guide - offset, 0, 0]
    end = (radial + [t.anchor + offset, 0, 0]) @ R.T
    chord = end - start
    span = np.linalg.norm(chord, axis=1, keepdims=True)
    if np.any((span >= t.housing) | (span <= 0)):
        raise SpecError("Bowden housing cannot span sockets")
    along = chord / span
    normal = radial + radial @ R.T
    normal -= along * (normal * along).sum(axis=1, keepdims=True)
    normal /= np.linalg.norm(normal, axis=1, keepdims=True)
    # Invert chord / length = sin(half angle) / half angle.
    lo, hi = 0.0, np.pi
    for _ in range(30):
        mid = (lo + hi) / 2
        longer = np.sin(mid) * t.housing > span * mid
        lo, hi = np.where(longer, mid, lo), np.where(longer, hi, mid)
    radius = t.housing / (2 * mid)
    angle = mid[:, None] * np.linspace(-1, 1, samples)[None, :, None]
    path = (start + end)[:, None] / 2 + radius[:, None] * (
        along[:, None] * np.sin(angle)
        + normal[:, None] * (np.cos(angle) - np.cos(mid[:, None]))
    )
    return path, radius[:, 0]


def closing_force(t, radii):
    """Upstream tension at incipient closure against the return spring only."""
    return t.return_force * np.exp(t.friction * t.housing / radii)
