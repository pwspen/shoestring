"""Cord centrelines. Wrist frame, then local palm coordinates for the tails."""

import math

import numpy as np

from robot.arm import bowden, hand, tripod
from robot.arm.spec import SpecError


def unit(v):
    return v / np.linalg.norm(v)


def turn(a, b, c):
    return math.acos(np.clip(unit(b - a) @ unit(c - b), -1.0, 1.0))


def rounded(points, radius):
    """Tangent relief needed around each virtual intersection, in its bend plane."""
    result = [points[0]]
    for a, b, c in zip(points, points[1:], points[2:]):
        theta = turn(a, b, c)
        if theta < 1e-7:
            continue
        reach = radius * math.tan(theta / 2)
        if reach >= min(math.dist(result[-1], b), math.dist(b, c)):
            raise SpecError("insufficient room for cord bend")
        u, v = unit(b - a), unit(c - b)
        n = unit(v - u * (u @ v))
        start = b - reach * u
        result.extend(
            start + radius * (math.sin(t) * u + (1 - math.cos(t)) * n)
            for t in np.linspace(0, theta, 13)
        )
    return np.array([*result, points[-1]])


def outlets(arm):
    t = arm.tripod
    return (
        np.array(tripod.eyes(arm) + bowden.ports(t)) * arm.bank.exit_radius / t.radius
    )


def idler_turn(arm):
    # Common internal tangent of the pulley pitch circle and inlet bend.
    t = arm.tripod
    angle = math.radians(t.flare)
    r = t.cord_bend
    dx = t.fan - t.pulley_offset + r * math.sin(angle)
    dy = t.radius - arm.bank.exit_radius - r * (1 + math.cos(angle))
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
        start = np.array([x - t.pilot, y, z])
        if i >= 3:
            paths.append(np.array([start, [x + t.flange - t.ferrule_depth, y, z]]))
            continue
        radial = np.array([0, y, z]) / arm.bank.exit_radius
        axis = np.array([1.0, 0, 0])
        wheel = start + (t.pulley_offset + t.pilot) * axis + radius * radial
        exit = -t.guide * axis + t.radius * radial

        def normal(a, radial=radial, axis=axis):
            return np.cos(a) * radial - np.sin(a) * axis

        first = np.linspace(0, turn, 13)[:, None]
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
    """From the three distal sockets to a closing tangent in each rotor plane."""
    t = arm.tripod
    ends = bowden.seats(t)
    for i, start in enumerate(ends):
        side = 1 if i == 0 else -1
        z = 0 if i < 2 else hand.lower_axis(arm)
        guide = np.array(
            [t.turn if i < 2 else t.lower_turn, side * t.turn_width if i < 2 else 0, z]
        )
        centre = np.array([arm.links["hand"].length, side * arm.claw.offset, z])
        u = unit(guide - centre)
        v = np.cross([0, 0, side], u)
        k = t.finger_radius / math.dist(guide, centre)
        end = centre + t.finger_radius * (k * u + math.sqrt(1 - k * k) * v)
        yield np.array([start, guide, end])


def angles(arm, p, d):
    """Bore departure, cup entry and turn at the tool swivel in radians."""
    loop = bowden.loop(arm, p, d)
    rotation = bowden.rotation(p, d)
    path = tripod.route(arm, p, d)
    return {
        "wrist": path.first[:, 0],
        "cup": path.last[:, 0],
        "outlet": [
            turn(start - rotation.T @ v, start, guide)
            for v, (start, guide, _) in zip(loop.outlet, tails(arm), strict=True)
        ],
        "wrap": (loop.first + loop.second)[:, 0],
    }


def closing(arm, deflections):
    t = arm.tripod
    extra = np.array([turn(*tail) for tail in tails(arm)])
    wrap = extra + deflections["outlet"] + deflections["wrap"]
    return t.return_force * np.exp(t.friction * wrap)


def wrist_lines(arm, p, d):
    """Continue through each cup to the bearing face of its stopper."""
    t = arm.tripod
    path = tripod.route(arm, p, d)
    seats = path.end + (t.plate + t.cup_lip) * path.outlet
    return [
        np.vstack((points, seat))
        for points, seat in zip(path.paths(t.cord_bend), seats, strict=True)
    ]


def housings(arm, p, d):
    path = bowden.loop(arm, p, d)
    first = path.start - [arm.tripod.ferrule_depth, 0, 0]
    return np.concatenate((first[:, None, :], path.paths()), axis=1)


def ends(arm, p, d):
    r = arm.tripod.cord_bend
    rotation = bowden.rotation(p, d)
    return {
        "feed": fan(arm),
        "tails": [rounded(path, r) @ rotation.T for path in tails(arm)],
    }


def couplers(arm, openings=None):
    """Inline disconnect envelopes in the tool frame. None sweeps the stroke."""
    t = arm.tripod
    if t.link_od <= arm.tendon.line or t.link_length <= 0:
        raise SpecError("disconnect must fit the line")
    lo, hi = np.radians(t.finger_range)
    for i, (a, b, c) in enumerate(tails(arm)):
        u = unit(b - a)
        far = t.link_open[i]
        near = far - t.finger_radius * (hi - lo)
        if openings is not None:
            near = far = far - t.finger_radius * (hi - np.clip(openings[i], lo, hi))
        start, end = near - t.link_length / 2, far + t.link_length / 2
        tangent = math.dist(a, b) - t.cord_bend * math.tan(turn(a, b, c) / 2)
        if start < 0 or end > tangent:
            raise SpecError("detachable link enters a bend")
        yield np.array([a + start * u, a + end * u])
