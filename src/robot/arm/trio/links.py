"""Both tube centers at Z=0. Ears on the upper link share a clocking flat."""

import numpy as np
from manifold3d import CrossSection
from manifold3d import Manifold as M

from robot.arm import bench

from .layout import AXLE, P, S, bolt_y, box, mount, pin

REAR = P.rim_low - AXLE.spacer
FRONT = P.rim_high + AXLE.spacer
BACK = REAR - P.fork_wall
END = FRONT + P.fork_wall
FLUSH = END - BACK
OVERHANG = (AXLE.length - FLUSH) / 2
SCREWS = (BACK + REAR) / 2, (END + FRONT) / 2
STOP_X = P.support_seat + 4
STOP_Y = (P.fore_offset - P.offset) / 2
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


def rail(drop):
    """Parallel edges of an arc from the socket to the axle, in XY."""

    start = np.array([15 - P.support_seat, -P.offset])
    if not drop:
        normal = np.array([start[1], -start[0]]) / np.linalg.norm(start)
        centers = np.array([start, [0, 0]])
    else:
        midpoint = np.array([start[0] / 2, -drop])
        points = np.array([start, midpoint])
        center = np.linalg.solve(2 * points, (points**2).sum(axis=1))
        r = np.linalg.norm(center)
        dx, dy = (np.array([start, [0, 0]]) - center).T
        a, b = np.arctan2(dy, dx)
        angles = np.linspace(a, b, 49)
        normal = -np.column_stack((np.cos(angles), np.sin(angles)))
        centers = center - r * normal
    return centers + 14 * normal, centers - 14 * normal


def cheek(inner, side, drop):
    """Inward face at inner. Both rails follow the same straight path."""
    low = inner + min(side, 0) * P.fork_wall
    hub = pin(0, 0, low, 14, P.fork_wall)
    knee = pin(-P.support_seat + 15, -P.offset, low, 14, P.fork_wall)
    throat = along(-P.support_seat + 1, 0, 12, 6).translate((0, -P.offset, 12 * side))

    top, bottom = rail(drop)
    strip = CrossSection([np.vstack((bottom, top[::-1]))]).extrude(P.fork_wall)
    arm = strip.translate((0, 0, low)) + hub + knee
    arm += M.batch_hull([knee, throat])
    arm += box(12, 0, low, 24, 18, P.fork_wall)
    arm -= pin(0, 0, low - 1, AXLE.bore, P.fork_wall + 2)
    arm -= box(12, 0, low - 1, 24, 1.6, P.fork_wall + 2)
    return arm - bolt_y(17, low + P.fork_wall / 2, 20)


def support(stop=True):
    body = cheek(REAR, -1, 0) + cheek(FRONT, 1, 0)
    body += socket(P.support_seat).rotate((0, 0, 180)).translate((0, -P.offset, 0))
    if stop:
        body += M.batch_hull(
            [
                box(-STOP_X, STOP_Y - 1, -15, 12, 2, 30),
                box(-STOP_X, 22, -7, 18, 3, 14),
            ]
        )
    return body


def forearm(stop=True):
    # A pair of outboard ribs carries the seat over both helical paths.
    body = socket(P.fore_seat).rotate((-90, 0, 0)).translate((0, -P.fore_offset, 0))
    for z in (P.rim_low - 5, P.rim_high - 1):
        body += M.batch_hull(
            [
                pin(35, -42, z, 8, 6),
                pin(50, -25, z, 7, 6),
                pin(P.fore_seat + 2, -P.fore_offset, z, 8, 6),
            ]
        )
    body -= along(P.fore_seat, 0, bench.BORE / 2, P.socket + 1).translate(
        (0, -P.fore_offset, 0)
    )
    if stop:
        # Leave an open lane for the upper strand at full fold.
        for z in (-15, 9):
            body += M.batch_hull(
                [
                    box(STOP_X, -STOP_Y - 1, z, 12, 2, 6),
                    box(STOP_X, -P.fore_offset + 18, z, 14, 2, 6),
                ]
            )
    return body
