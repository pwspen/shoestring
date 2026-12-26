"""Geometry constraints on the moving socket. The free exterior comes from the density field."""

from math import cos, radians, sin

import numpy as np

from robot.arm import bench

from . import links
from .layout import P, box, pin


def contacts(d):
    """Outward travel is bounded by two tangent planes in the rotor frame."""
    rear = radians(P.extension) - d.angle
    fold = d.angle - radians(P.rotor_fold)
    pitch = 2 * d.r + d.cord / 2
    y = -d.fore_offset
    x = P.fore_seat + P.socket * 0.4
    yield rear, (pitch - y * sin(rear)) / cos(rear), y
    yield fold, x, (pitch - x * cos(fold)) / sin(fold)


def strip(angle, x, y, *, inset=0):
    """Only the small planar bearing area behind a taut strand is mandatory."""
    return (
        box(1.5 + inset / 2, 0, -8, 3 - inset, 13, 16)
        .rotate((0, 0, np.rad2deg(angle)))
        .translate((x, y, 0))
    )


def regions(d):
    start = P.fore_seat
    end = start + P.socket
    y = -d.fore_offset
    # A minimum wall at the bore and annular seats for the fasteners.
    fixed = links.along(start - 3, 0, bench.BORE / 2 + 2.6, P.socket + 3).translate(
        (0, y, 0)
    )
    for station in links.STATIONS:
        fixed += pin(start + station, y - links.PINCH, -9, 7, 9 + links.BOSS_TOP)
    # Loose stock bounded by the print bed, insertion end and cord half spaces.
    width, depth, _ = P.print_volume
    stock = box(
        (end - width / 2) / 2,
        y - 34 + depth / 2,
        -P.rotor_half_width,
        end + width / 2,
        depth,
        2 * P.rotor_half_width,
    )
    for angle, x, y in contacts(d):
        fixed += strip(angle, x, y)
        stock = stock.trim_by_plane((cos(angle), sin(angle), 0), 2 * d.r + d.cord / 2)
    return links.trim(d, fixed, release=True), links.trim(d, stock, release=True)


def interfaces(d, x, y, z, union):
    """Cover only the bore, end seat, individual bolt lands and stop faces.

    The extra stock here allows for interpolation of the level set.
    Exact holes, split, fastener recesses and tangent planes come from CAD.
    """
    u = x - P.fore_seat
    v = y + d.fore_offset
    skin = np.minimum(
        bench.BORE / 2 + 3.5 - np.hypot(v, z), np.minimum(u + 4, P.socket + 1 - u)
    )
    for station in links.STATIONS:
        boss = np.minimum(
            7.8 - np.hypot(u - station, v + links.PINCH), links.BOSS_TOP + 0.8 - z
        )
        skin = union(skin, boss)
    for a, cx, cy in contacts(d):
        depth = (x - cx) * cos(a) + (y - cy) * sin(a)
        along = (y - cy) * cos(a) - (x - cx) * sin(a)
        patch = np.minimum(
            2.5 - np.abs(depth - 1.5), np.minimum(7.5 - np.abs(along), 9 - z)
        )
        skin = union(skin, patch)
    return skin
