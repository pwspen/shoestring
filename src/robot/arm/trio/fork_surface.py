"""Fair the density surface into the functional faces before drilling the fork."""

import numpy as np
from scipy import ndimage

from robot.arm import bench

from . import fork_fit, links
from .fork_clamps import AXLE_X, stations
from .layout import P


def union(a, b, width):
    return np.maximum(a, b) + np.maximum(0, width - np.abs(a - b)) ** 2 / (4 * width)


def limit(a, b, width):
    return -union(-a, -b, width)


def blend(field, origin, step):
    i, j, k = np.ogrid[tuple(slice(n) for n in field.shape)]
    x, y, z = [origin[t] + step * v for t, v in enumerate((i, j, k))]
    h = np.abs(z)
    # Smooth the distance to the moving parts before intersecting. Near
    # the axle the ground spacer faces locate the jaws instead.
    distance, low, _, pitch = fork_fit.swept_distance()
    smooth = ndimage.gaussian_filter(distance, 1.5 / pitch)
    points = np.broadcast_arrays((x - low[0]) / pitch, (y - low[1]) / pitch, h / pitch)
    room = (
        ndimage.map_coordinates(smooth, points, order=1, mode="nearest")
        - P.fork_gap
        - 1.0
    )
    # The filtered density saturates a few millimetres from its zero.
    # Recover a distance field so fairing remains local to intersections.
    occupied = field > 0
    signed = ndimage.distance_transform_edt(occupied) - ndimage.distance_transform_edt(
        ~occupied
    )
    body = ndimage.gaussian_filter(signed * step, 1.3 / step)
    radius = np.hypot(y, z)
    back = P.support_seat + P.socket
    sleeve = limit(
        bench.BORE / 2 + 3.5 - radius, -x - P.support_seat + P.fork_lip + 1, 2
    )
    body = union(body, sleeve, 10)
    # Grow a convex underside out of the sleeve. The alignment plane
    # shaves a flat across it, with no vertical pad walls.
    center = x + P.support_seat + P.socket / 2
    crown = 17 - np.sqrt((center * 0.66) ** 2 + (y * 1.18) ** 2 + (z + 20) ** 2)
    body = union(body, crown, 11)
    for cx, cy in stations():
        boss = limit(7.2 - np.hypot(x - cx, y - cy), z + links.NUT_SEAT + 2, 3)
        boss = limit(boss, links.BOSS_TOP + 1.5 - z, 3)
        body = union(body, boss, 6)
    # A bearing annulus and a transverse seat on each ear. Round the
    # outer surface onto both lands in the same implicit field.
    ring = 11.0 - np.hypot(x, y)
    boss = limit(
        7.9 - np.hypot(x - AXLE_X, h - links.SCREWS[1]), y + links.NUT_SEAT + 2, 3
    )
    boss = limit(boss, links.BOSS_TOP + 2 - y, 3)
    ends = union(ring, boss, 10)
    body = union(body, ends, 7)
    # Constrain only the moving channel and the two faces of the axle.
    # Ease away from the shaft without cutting across the free cheek.
    reach = np.maximum(-x - 9, 0)
    rise = 1 - np.exp(-((reach / 6) ** 2))
    # The spacer contact plane runs into a shallow relief and then
    # follows the swept rotor, rather than imprinting the voxel boundary.
    room = union(room, 23 - np.hypot(x, y), 6)
    # Taper the extra sampling margin near the captive nut roofs.
    # The final solid still has to pass the independent clearance sweep.
    room += 1.4 * np.exp(-(((x - AXLE_X) / 13) ** 2))
    body = limit(body, room, 4)
    throat = union(h - links.FRONT + 0.2 - 0.6 * rise, -x - 51, 8)
    cap = links.END + 0.2 - 0.55 * rise + np.maximum(-x - 16, 0) ** 2 / 60 - h
    body = limit(body, throat, 3)
    body = limit(body, cap, 3)
    return limit(body, x + back + 1.5, 3)
