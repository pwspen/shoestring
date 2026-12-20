"""Cord centrelines. Wrist frame, then local palm coordinates for the tails."""

import math

import numpy as np

from robot.arm import bowden, fairlead, tripod
from robot.arm.spec import SpecError


def unit(v):
    return v / np.linalg.norm(v)


def outlets(arm):
    t = arm.tripod
    if arm.split.enabled:
        return (
            np.vstack(
                (
                    np.array(tripod.eyes(arm)) * np.array(arm.split.throat)[:, None],
                    np.array(bowden.ports(t)) * arm.split.inlet,
                )
            )
            / t.radius
        )
    return (
        np.array(tripod.eyes(arm) + bowden.ports(t)) * arm.bank.exit_radius / t.radius
    )


def idler_turn(arm):
    # Common internal tangent of the pulley pitch circle and inlet bend.
    t = arm.tripod
    angle = math.radians(t.flare)
    r = t.cord_bend
    dx = t.fan - t.pulley_offset + r * math.sin(angle)
    dy = t.guide_radius - arm.bank.exit_radius - r * (1 + math.cos(angle))
    return math.atan2(dy, dx) + math.asin(2 * r / math.hypot(dx, dy))


def fan(arm):
    """Axial approach, rolling tangent and bellmouth entry, then housing stubs."""
    t = arm.tripod
    radius = t.cord_bend
    turn = idler_turn(arm)
    angle = math.radians(t.flare)
    x = -t.guide - t.fan
    paths = []
    for i, (y, z) in enumerate(outlets(arm)):
        start = np.array([x, y, z])
        if i >= 3:
            paths.append(np.array([start, [x + t.flange - t.ferrule_depth, y, z]]))
            continue
        if t.wide:
            throat = t.wide.top if i == 0 else t.wide.lower
            paths.append(np.array([start, [throat[0], y, z]]))
            continue
        radial = np.array([0, y, z]) / arm.bank.exit_radius
        axis = np.array([1.0, 0, 0])
        wheel = start + (t.pulley_offset) * axis + radius * radial
        exit = -t.guide * axis + t.guide_radius * radial

        def normal(a, radial=radial, axis=axis):
            return np.cos(a) * radial - np.sin(a) * axis

        first = np.linspace(0, turn, 25)[:, None]
        last = np.linspace(turn, angle, 13)[:, None]
        paths.append(
            np.vstack(
                (
                    start,
                    wheel - radius * normal(first),
                    exit + radius * (normal(last) - normal(angle)),
                )
            )
        )
    return paths


def tails(arm):
    """Straight closing tangents from the stop faces to the drums."""
    faces, contacts, _ = bowden.tangents(arm)
    return np.stack((faces, contacts), axis=1)


def angles(arm, p, d):
    loop = bowden.loop(arm, p, d)
    path = tripod.route(arm, p, d)
    if arm.tripod.wide:
        return {
            "wrist": path.turn + path.wrap,
            "ball": np.arccos(np.clip(path.v @ bowden.rotation(p, d)[:, 0], -1, 1)),
            "wrap": loop.wrap,
        }
    return {"wrist": path.first[:, 0], "ball": path.last[:, 0], "wrap": loop.wrap}


def closing(arm, deflections):
    t = arm.tripod
    return t.return_force * np.exp(t.friction * deflections["wrap"])


def wrist_lines(arm, p, d):
    """Continue through each ball to the bearing face of its stopper."""
    t = arm.tripod
    path = tripod.route(arm, p, d)
    seats = path.end + fairlead.land(arm.tripod) * path.v
    return [
        np.vstack((points, seat))
        for points, seat in zip(path.paths(t.cord_bend), seats, strict=True)
    ]


def housings(arm, p, d):
    path = bowden.loop(arm, p, d)
    first = path.start - [arm.tripod.ferrule_depth, 0, 0]
    return np.concatenate(
        (
            first[:, None, :],
            path.paths(),
            (path.end + path.outlet * arm.tripod.ferrule_depth)[:, None, :],
        ),
        axis=1,
    )


def ends(arm, p, d):
    rotation = bowden.rotation(p, d)
    faces, _, axes = bowden.tangents(arm)
    throat = faces - (arm.tripod.socket - arm.tripod.ferrule_depth) * axes
    return {
        "feed": fan(arm),
        "tails": [
            np.vstack((start, path)) @ rotation.T
            for start, path in zip(throat, tails(arm), strict=True)
        ],
    }


def couplers(arm, openings=None):
    """Inline disconnect envelopes in the tool frame. None sweeps the stroke."""
    t = arm.tripod
    if t.link_od <= arm.tendon.line or t.link_length <= 0:
        raise SpecError("disconnect must fit the line")
    lo, hi = np.radians(t.finger_range)
    for i, (a, b) in enumerate(tails(arm)):
        u = unit(b - a)
        far = t.link_open[i]
        near = far - t.finger_radius * (hi - lo)
        if openings is not None:
            near = far = far - t.finger_radius * (hi - np.clip(openings[i], lo, hi))
        start, end = near - t.link_length / 2, far + t.link_length / 2
        tangent = math.dist(a, b)
        if start < 0 or end > tangent:
            raise SpecError("detachable link enters a bend")
        yield np.array([a + start * u, a + end * u])
