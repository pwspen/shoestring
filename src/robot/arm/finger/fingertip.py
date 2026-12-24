"""Wearable TPU pinch pad, in mm. Z runs from the cuff to the picking edge."""

from math import cos, pi, sin
from pathlib import Path

import trimesh
from manifold3d import CrossSection, Manifold

WALL = 1.2
HALF_PAD = 6.5


def _socket(wall):
    # The bottom of the bore stays parallel to the contact face at Y = 0.
    def ring(rx, ry, z):
        points = [
            ((rx + wall) * cos(t), WALL + ry + (ry + wall) * sin(t), z)
            for t in (i * pi / 48 for i in range(96))
        ]
        if wall:
            points.extend([(-HALF_PAD, 0, z), (HALF_PAD, 0, z)])
        return points

    mouth = ring(10, 10, 0)
    seat = ring(7.5, 6, 16)
    return Manifold.hull_points(mouth + seat) + Manifold.hull_points(
        seat + ring(7.5, 6, 22)
    )


def _across(profile, half_width=15):
    """Sweep a YZ profile across the finger."""
    return (
        CrossSection([profile])
        .extrude(2 * half_width)
        .rotate((90, 0, 90))
        .translate((-half_width, 0, 0))
    )


def _from_back(profile, depth=30):
    return (
        CrossSection([profile]).extrude(depth).rotate((90, 0, 0)).translate((0, 25, 0))
    )


def fingertip():
    stop = _across([(0, 16), (WALL, 16), (5.6, 20.4), (5.6, 23), (0, 23)])
    shell = _socket(WALL) - (_socket(0) - stop)
    # Flare the nail opening at the cuff, rounding the two free corners.
    edge = [(5 - 2 * sin(i * pi / 32), 2 - 2 * cos(i * pi / 32)) for i in range(8, 17)]
    right = [(5, -1), (7 - 2**1.5, 0), *edge, (3, 15), (6, 21)]
    slot = _from_back(right + [(-x, z) for x, z in reversed(right)], 16)
    # Clip the wings back toward the fingertip stop and blend into the pad width.
    shell -= slot
    shell -= _across([(5.6, 20.4), (16, 15), (25, 15), (25, 24), (5.6, 24)])
    shell ^= _from_back(
        [(-14, -1), (14, -1), (14, 17), (HALF_PAD, 22), (-HALF_PAD, 22), (-14, 17)]
    )

    # The ramp supports the finger above an open-sided spring. The last mm
    # is a straight two-line picking edge, with no taper down to zero.
    tip = _across(
        [(0, 22), (5.6, 22), (5.2, 23), (0.8, 28), (0.8, 29), (0, 29)],
        HALF_PAD,
    )
    gap = _across([(0.9, 17.4), (3.9, 20.4), (3.9, 23), (0.9, 26)])
    solid = (shell + tip - gap).to_mesh()
    return trimesh.Trimesh(solid.vert_properties[:, :3], solid.tri_verts)


if __name__ == "__main__":
    path = Path("build/fingertip.stl")
    path.parent.mkdir(exist_ok=True)
    fingertip().export(path)
    print(path)
