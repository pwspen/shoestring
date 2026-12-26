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


def strip(angle, x, y):
    """Only the small planar bearing area behind a taut strand is mandatory."""
    return (
        box(1.5, 0, -8, 3, 13, 16)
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
        fixed += pin(start + station, y - links.PINCH, -9, 7, 18)
    # Loose stock bounded by the print bed, insertion end and cord half spaces.
    stock = box((end + 6) / 2, y - 2, -26, end - 6, 64, 52)
    for angle, x, y in contacts(d):
        fixed += strip(angle, x, y)
        stock = stock.trim_by_plane((cos(angle), sin(angle), 0), 2 * d.r + d.cord / 2)
    return links.trim(d, fixed, release=True), links.trim(d, stock, release=True)


def shell(d, field, x, y, z, structure, union, inside):
    """Blend minimum thicknesses into a variable shell, then approach both planes."""
    start = P.fore_seat
    end = start + P.socket
    radial = np.hypot(y + d.fore_offset, z)
    # Allow the solver to build up either side of the barrel. The hard
    # bore, split and fastener clearances are cut after surface extraction.
    stock = inside(inside(28 - radial, 25 - z), inside(x - 10, end + 1 - x))
    stock = union(
        stock,
        inside(inside(x - start, end - x), inside(14 - z, -y - d.fore_offset - 12)),
    )
    wall = inside(bench.BORE / 2 + 3.5 - radial, inside(x - start + 5, end + 2 - x))
    skin = union(wall, inside(field, stock))

    # Round the shoulder as a single surface before intersecting either
    # contact plane. Span the two washer lands with a capsule so they
    # cannot print through the sleeve as separate lobes.
    def round_join(a, b):
        return union(a, b, 9)

    shoulder = -round_join(
        np.abs(x - (start + 39) / 2) - (start + 21) / 2,
        -inside(21 - np.abs(y + d.fore_offset - 7), 16 - z),
    )
    skin = round_join(skin, shoulder)
    dx = np.maximum(
        0, np.abs(x - start - P.socket / 2) - (P.socket / 2 - links.STATIONS[0])
    )
    rail = inside(8 - np.hypot(dx, y + d.fore_offset + links.PINCH), 11 - z)
    skin = round_join(skin, rail)
    rear, fold = contacts(d)
    for sign, (a, cx, cy) in ((-1, rear), (1, fold)):
        depth = (x - cx) * cos(a) + (y - cy) * sin(a)
        along = (y - cy) * cos(a) - (x - cx) * sin(a)
        # Ease the trailing edge into the sleeve instead of prolonging
        # the flat to the end of the design region.
        runout = np.maximum(sign * along - 6, 0)
        drop = runout**2 / 4 if sign < 0 else 2.1 * np.tanh(runout**2 / 145)
        relief = np.maximum(z - 8, 0) ** 2 / 56 + drop
        # Keep the contact face in the strand band. Outside the band the
        # swept web can wrap around either end of the face.
        release = np.maximum(z - P.rotor_lane, 0) ** 2 / 3
        skin = inside(skin, depth + 0.45 - relief + release)
    return union(inside(field, structure), skin)


def fair(d, field, origin, step):
    """Fair the rear shoulder across the junction of the web and the two flats."""
    from scipy.ndimage import gaussian_filter

    i, j, k = np.ogrid[tuple(slice(n) for n in field.shape)]
    x, y, z = origin[0] + step * i, origin[1] + step * j, np.abs(origin[2] + step * k)
    a, cx, cy = next(contacts(d))
    along = (y - cy) * cos(a) - (x - cx) * sin(a)
    depth = (x - cx) * cos(a) + (y - cy) * sin(a)
    # Approach the flat continuously from both the tube end and side walls.
    # Release into the web on the drum side.
    back = (
        depth
        + 1.1
        - np.maximum(z - 7, 0) ** 2 / 19
        - np.maximum(-along - 5, 0) ** 2 / 9
    )
    web = along - 8
    cap = np.maximum(back, web) + np.maximum(0, 14 - np.abs(back - web)) ** 2 / 56
    u = np.clip(np.minimum((depth + 32) / 9, (16 - depth) / 10), 0, 1)
    weight = u * u * (3 - 2 * u)
    weight = weight * np.clip((26 - along) / 14, 0, 1)
    rounded = np.minimum(field, cap)
    surface = gaussian_filter(rounded, 3 / step)
    # Compensate for rounding at the center of the stop. The exact
    # tangent plane trims the allowance before checking pad coverage.
    return field + weight * (
        surface - field + 1.4 * np.exp(-((along / 10) ** 4 + (z / 12) ** 4))
    )
