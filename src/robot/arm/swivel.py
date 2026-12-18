"""Optimistic direct routing with a freely steering pulley on each incoming line."""

import math

import numpy as np

from robot.arm import bowden, catalog, fairlead, tripod


def sweep(arm, poses, radii, offsets):
    """Ideal steering, frictionless bearings and point loads at the seated balls.

    Positive offset moves the axle toward the hand relative to its cap station.
    Compare both stock rear shafts with the shortest available front shaft.
    """
    t, stock = arm.tripod, catalog.load().cardan
    rot = np.stack([bowden.rotation(*pose) for pose in poses])
    axes = np.stack(
        (np.broadcast_to([0, -1, 0], rot[:, :, 2].shape), rot[:, :, 2]), axis=2
    )
    lo, hi = tripod.limits(arm)
    r = t.cord_bend
    feed = arm.bank.exit_radius
    n = np.array(tripod.eyes(arm)) / t.radius
    shoulder = stock.length / 2 - stock.socket_depth
    face = shoulder + min(stock.lengths) + fairlead.rise(t)
    for radius in radii:
        point = np.column_stack((np.full(3, face), radius * n)) @ rot.transpose(0, 2, 1)
        lateral = point[:, :, 1:] - feed * n
        distance = np.linalg.norm(lateral, axis=2)
        # At zero lateral separation steering is undefined. Check the
        # continuous pitch arc to A as well as the discrete cone samples.
        limit = math.radians(t.tilt)
        flip = radius * math.cos(limit) - face * math.sin(limit) <= feed
        normal = lateral / np.maximum(distance[:, :, None], 1e-15)
        for shaft in stock.lengths:
            for offset in offsets:
                dx = (
                    point[:, :, 0]
                    + shoulder
                    + shaft
                    + t.flange
                    - t.pulley_offset
                    - offset
                )
                # Tangent from the pulley pitch circle to the moving termination.
                hyp = np.hypot(dx, distance - r)
                if np.any(hyp <= r):
                    continue
                turn = np.arctan2(distance - r, dx) + np.arcsin(r / hyp)
                v = np.concatenate(
                    (np.cos(turn)[:, :, None], np.sin(turn)[:, :, None] * normal),
                    axis=2,
                )
                jac = np.cross(point, v) @ axes
                matrix = np.concatenate(
                    (-jac.transpose(0, 2, 1), np.ones((len(rot), 1, 3))), axis=1
                )
                if np.any(abs(np.linalg.det(matrix)) < 1e-14):
                    continue
                inv = np.linalg.inv(matrix)
                tension = inv[:, :, 2] * 3 * t.pretension
                gain = np.linalg.norm(inv[:, :, :2], axis=2)
                disk = np.min(np.minimum(tension - lo, hi[::2] - tension) / gain)
                yield shaft, radius, offset, flip, np.degrees(turn.min()), disk
