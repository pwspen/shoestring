"""First-order demands for three independent pulls, in SI. No contact-force inference."""

from math import pi

import numpy as np

from robot.arm import bowden, tripod, wide_wrist


def stiffness(s):
    """Equivalent torque per radian, assuming uniform curvature and no preload."""
    p = s.p
    t, w = p.return_band
    r = p.drum + t / 2
    length = s.pin - s.face - s.f.plate + r * (pi / 2 - s.hi)
    root = p.modulus * t * w * r**2 / length
    l, depth, width = p.flex
    tip = p.modulus * width * depth**3 / (12 * l)
    l, depth, width = p.lateral
    yaw = p.modulus * depth * width**3 / (12 * l)
    return root, tip, yaw


def drum(s):
    return s.p.drum + s.arm.tendon.line / 2


def motion(s, q):
    """Root + flexure, with a floating equalizer and neutral splay housings."""
    curl, spread = s.p.lever
    thumb = drum(s) * (s.hi - q.opening) + curl * q.bend
    difference = 0 if q.other is None else curl * (q.other - q.bend)
    return np.array([thumb, thumb + difference / 2, spread * q.spread])


def free_bend(s, opening):
    root, tip, _ = stiffness(s)
    return root * (s.hi - opening) / drum(s) * s.p.lever[0] / tip


def forces(s, q):
    """Required line tensions if the stiffer demand wins and a stop takes the excess."""
    root, tip, yaw = stiffness(s)
    proximal = root * (s.hi - q.opening) / drum(s)
    distal = tip * q.bend / s.p.lever[0]
    branch = tip * (q.other if q.other is not None else q.bend) / s.p.lever[0]
    return np.array(
        [
            max(proximal, distal),
            2 * max(proximal, distal, branch),
            2 * yaw * q.spread / s.p.lever[1],
        ]
    )


def strains(s, q):
    p = s.p
    r = p.drum + p.return_band[0] / 2
    length = s.pin - s.face - s.f.plate + r * (pi / 2 - s.hi)
    return np.array(
        [
            r * (s.hi - q.opening) / length,
            p.flex[1] * max(q.bend, q.other or 0) / (2 * p.flex[0]),
            p.lateral[2] * q.spread / (2 * p.lateral[0]),
        ]
    )


def upstream(arm):
    """Use today's split housings as a loss proxy. Excludes the new hand guides."""
    loops = [
        bowden.loop(arm, *q, jointed=True) for q in wide_wrist.poses(arm.wide_wrist, 16)
    ]
    loss = np.exp(arm.tripod.friction * np.max([loop.wrap for loop in loops], axis=0))
    floor, limits = tripod.limits(arm)
    return loss, floor, limits[1::2][tripod.FINGER_ORDER]


def leads(s):
    """Re-aim the two socket tangents, preserving the bottom transfer guide."""
    from dataclasses import replace

    trial = replace(s.arm, fingers=replace(s.f, station=s.pin, knuckle=drum(s)))
    curl = list(zip(*bowden.hand_tangents(trial), strict=True))
    curl[2] = tuple(a[2] for a in bowden.hand_tangents(s.arm))
    return curl


def offsets(s, q):
    """Centreline arcs only where a tendon would cross a soft joint."""
    from robot.arm.paddle.model import Y, Z, fan, turn

    p = s.p
    curl, spread = p.lever
    samples = np.linspace(0, 1, 33)
    for i, name in enumerate(("thumb", "upper", "lower")):
        lane = (0, 1, -1)[i]
        base, mid, _ = s.frames(q, lane)
        bend = q.other if lane < 0 and q.other is not None else q.bend
        yield (
            name + " curl",
            np.array(
                [
                    mid.bend(s.start - s.split_end, u * p.flex[0], -u * bend, turn).at(
                        -curl * Y
                    )
                    for u in samples
                ]
            ),
        )
        if lane:
            yield (
                name + " spread",
                np.array(
                    [
                        base.bend(p.heel, u * p.lateral[0], u * q.spread, fan).at(
                            spread * Z
                        )
                        for u in samples
                    ]
                ),
            )
