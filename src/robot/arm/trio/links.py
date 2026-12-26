"""Both tube centers at Z=0. The two elbow collars pinch across Z."""

import numpy as np
from manifold3d import CrossSection
from manifold3d import Manifold as M

from robot.arm import bench

from .layout import AXLE, TRAVEL, P, S, bolt_y, box, mount, pin

REAR = P.rim_low - AXLE.spacer
FRONT = P.rim_high + AXLE.spacer
BACK = REAR - P.fork_wall
END = FRONT + P.fork_wall
FLUSH = END - BACK
OVERHANG = (AXLE.length - FLUSH) / 2
SCREWS = (BACK + REAR) / 2, (END + FRONT) / 2
PINCH = 26
STATIONS = (12, P.socket - 12)


def along(x, z, r, length):
    return pin(0, 0, 0, r, length).rotate((0, 90, 0)).translate((x, 0, z))


def socket(start):
    shell = along(start - 7, 0, S, P.socket + 7)
    shell += box(start + P.socket / 2, 0, -34, P.socket, 18, 34)
    shell -= along(start, 0, bench.BORE / 2, P.socket + 1)
    shell -= box(start + P.socket / 2, 0, -37, P.socket + 2, 2, 37)
    for x in STATIONS:
        shell -= bolt_y(start + x, -29, 24)
    return shell


def lift():
    # Rear web passes behind the pinion, then curves into the center plane.
    pad = pin(0, 0, P.lift_face, 28, P.web)
    knee = pin(P.seat - 19, -P.offset, P.lift_face, 18, P.web)
    throat = along(P.seat - 7, 0, S, 6).translate((0, -P.offset, 0))
    web = M.batch_hull([pad, knee]) + M.batch_hull([knee, throat])
    web = mount(web.translate((0, 0, -P.lift_face)), 60).translate((0, 0, P.lift_face))
    return web + socket(P.seat).translate((0, -P.offset, 0))


def support():
    from . import fork

    return fork.solution()[0]


def rounded(radius, length, fillet):
    """Round both ends of an axial cylinder before blending its hull."""
    t = np.linspace(0, np.pi / 2, 9)
    corner = np.column_stack(
        (radius - fillet + fillet * np.sin(t), fillet * (1 - np.cos(t)))
    )
    top = corner[::-1] * [1, -1] + [0, length]
    return M.revolve(
        CrossSection([np.vstack(([0, 0], corner, top, [0, length]))]), quality=64
    )


def flare(d):
    """Centers, radii, thicknesses and end rounds for one socket cheek."""
    return (
        (24, -47, 12, 8, 3.9),
        (47, -33, 10, 8, 3.9),
        (P.fore_seat + 1, 3 - d.fore_offset, 13, 12, 5),
        (P.fore_seat + 20, 1 - d.fore_offset, 10, 11, 5),
    )


def fold_pad(d):
    """Flat tangent to the upper free strand at the folded limit."""
    a = d.angle - np.deg2rad(P.rotor_fold)
    x = P.fore_seat + P.socket / 2
    y = (2 * d.r + d.cord / 2 - x * np.cos(a)) / np.sin(a)
    return rounded(13, 9, 2.5).rotate((0, 90, np.rad2deg(a))).translate((x, y, 0))


def socket_parts(d):
    y = -d.fore_offset
    start = P.fore_seat
    # Rear face is parallel to the lower free span at full extension.
    tilt = np.deg2rad(P.extension) - d.angle
    x = (2 * d.r + d.cord / 2 - y * np.sin(tilt)) / np.cos(tilt)
    flat = rounded(17, 8, 3).rotate((0, 90, np.rad2deg(tilt))).translate((x, y, 0))
    # Leave the folded contact to the pad alone, clear of the barrel.
    barrel = (
        rounded(S - (0.9 if d.standoff else 0), P.socket + 4, 3)
        .rotate((0, 90, 0))
        .translate((start - 4, y, 0))
    )
    # One continuous rounded spine takes both clamp screws.
    bosses = [
        rounded(7.5, 18, 2).translate((start + station, y - PINCH, -9))
        for station in STATIONS
    ]
    return flat, barrel, bosses


def forearm(d):
    flat, barrel, bosses = socket_parts(d)
    body = M.batch_hull([flat, barrel, *bosses])
    if d.standoff:
        body += fold_pad(d)
    # Broad flared cheeks carry the socket into the rim, leaving a clear
    # channel for both grooves and both changing tangents.
    cheek = M.batch_hull(
        [
            rounded(radius, depth, fillet).translate((cx, cy, 8))
            for cx, cy, radius, depth, fillet in flare(d)
        ]
    )
    body += cheek + cheek.mirror((0, 0, 1))
    return trim(d, body)


def split_tool(d):
    # Carry the split through the outer edge of the end seat. Drilling
    # the root across the kerf avoids a square crack tip.
    root = P.fore_seat - P.rotor_split
    end = P.fore_seat + P.socket + 1
    y = -d.fore_offset
    top = y - bench.BORE / 2 + 2
    depth = top - (y - 38)
    slot = box((root + end) / 2, top - depth / 2, -1, end - root, depth, 2)
    relief = (
        pin(0, 0, 0, P.rotor_relief, depth).rotate((90, 0, 0)).translate((root, top, 0))
    )
    return slot + relief


NUT_FLATS, NUT_HEIGHT = (n * 1000 for n in bench.STOCK.bolts["m4"].nut)
NUT_SEAT = 9
BOSS_TOP = NUT_SEAT + P.nut_slot_height + P.nut_roof


def nut(flats=NUT_FLATS, height=NUT_HEIGHT):
    return pin(0, 0, NUT_SEAT, flats / np.sqrt(3), height, quality=6).rotate((0, 0, 30))


def nut_tool(flats=P.nut_slot_width, height=P.nut_slot_height):
    # Slide from the free edge along +Y between two parallel flats.
    # The far end of the hex locates the thread under the screw.
    seat = nut(flats, height)
    return M.batch_hull([seat, seat.translate((0, -32, 0))])


def trim(d, body, *, release=False):
    y = -d.fore_offset
    start = P.fore_seat
    end = start + P.socket
    body -= along(start, 0, bench.BORE / 2, P.socket + 2).translate((0, y, 0))
    if release:
        body -= split_tool(d)
    else:
        body -= box(start + P.socket / 2, y - 19, -1, P.socket + 2, 38, 2)
    for station in STATIONS:
        body -= pin(start + station, y - PINCH, -30, 2.25, 60)
        body -= pin(start + station, y - PINCH, -30, 5.7, 21)
        if release:
            body -= nut_tool().translate((start + station, y - PINCH, 0))
        else:
            body -= pin(start + station, y - PINCH, 9, 5.7, 21)
    if d.standoff:
        return body
    # Open the inboard side for direct contact with the bare tube.
    body -= along(0, d.edge(1, 2, TRAVEL)[1], 7.5, end + 2).translate((0, y + 23, 0))
    return body
