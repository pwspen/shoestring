"""Six pullers. Three wrist tendons with diverging guides, thumb, pair curl and splay.

The attachment holes and inverse kinematics use the same end points. Free
lengths exclude constant routing and spring compression. Radians and metres.
"""

import math
from dataclasses import dataclass, replace
from functools import lru_cache

import numpy as np

from robot.arm import (
    bowden,
    cardan,
    catalog,
    distribution,
    fairlead,
    fingers,
    grasp,
    hand,
    parts,
    tool,
)
from robot.arm.solid import Hinge
from robot.arm.spec import Arm, SpecError

DIGITS = fingers.DIGITS
CHANNELS = ("wrist_A", "thumb", "wrist_B", "splay", "wrist_C", "pair")
FINGER_ORDER = [grasp.PORTS.index(name) for name in CHANNELS[1::2]]


def eyes(arm: Arm):
    return _eyes(arm.tripod)


def _eyes(t):
    # Station one points up, with positive bank angle towards forearm +Y.
    return [
        (t.radius * math.sin(a), t.radius * math.cos(a))
        for a in (0, math.tau / 3, 2 * math.tau / 3)
    ]


def project(t, pitch, side):
    """Clamp to the cone or scale both hinge angles into the trial envelope."""
    if t.wide:
        w = t.wide
        norm = (
            abs(math.degrees(pitch) / w.pitch) ** w.exponent
            + abs(math.degrees(side) / w.side) ** w.exponent
        ) ** (1 / w.exponent)
        return pitch / max(1, norm), side / max(1, norm)
    angle = math.radians(t.tilt)
    forward = math.cos(pitch) * math.cos(side)
    if forward >= math.cos(angle) - 1e-12:
        return pitch, side
    y, z = math.sin(side), math.sin(pitch) * math.cos(side)
    scale = math.sin(angle) / math.hypot(y, z)
    return math.atan2(z * scale, math.cos(angle)), math.asin(y * scale)


@dataclass(frozen=True)
class Route:
    """Fixed rounded exit, free tangent and freely aligning ball termination."""

    converged: bool
    start: np.ndarray
    end: np.ndarray
    first: np.ndarray
    last: np.ndarray
    v: np.ndarray
    length: np.ndarray
    inlet: np.ndarray

    def paths(self, radius):
        paths = []
        for a, b, u, v, theta in zip(
            self.start, self.end, self.inlet, self.v, self.first[:, 0], strict=True
        ):
            if theta < 1e-8 or not self.converged:
                paths.append(np.stack((a, b)))
                continue
            n = (v - u * math.cos(theta)) / math.sin(theta)
            phi = np.linspace(0, theta, 13)[:, None]
            arc = a + radius * (np.sin(phi) * u + (1 - np.cos(phi)) * n)
            paths.append(np.vstack((arc, b)))
        return paths


def route(arm, pitch, side):
    if arm.tripod.wide:
        from robot.arm import wide_wrist

        return wide_wrist.route(arm, pitch, side)
    return _route(arm.tripod, pitch, side)


@lru_cache(maxsize=32)
def _route(t, pitch, side):
    # Solve the forward tangent from the bell to the ball centre.
    points = _eyes(t)
    start = np.column_stack(
        (np.full(3, -t.guide), np.array(points) * t.guide_radius / t.radius)
    )
    rot = bowden.rotation(pitch, side)
    end = (
        np.column_stack((np.full(3, t.anchor + t.plate + fairlead.rise(t)), points))
        @ rot.T
    )
    inlet = np.array([fairlead.direction(t, p) for p in points])
    delta = end - start
    axial = (delta * inlet).sum(axis=1, keepdims=True)
    transverse = delta - axial * inlet
    height = np.linalg.norm(transverse, axis=1, keepdims=True)
    normal = transverse / np.maximum(height, 1e-15)
    r = t.cord_bend
    hyp = np.hypot(axial, height - r)
    first = np.arctan2(height - r, axial) + np.arcsin(r / np.maximum(r, hyp))
    v = np.cos(first) * inlet + np.sin(first) * normal
    last = np.arccos(np.clip(v @ rot[:, 0], -1, 1))[:, None]
    free = np.sqrt(np.maximum(0, hyp**2 - r**2))
    length = (free + r * first)[:, 0]
    valid = np.all(free > fairlead.land(t)) and np.all(first < math.pi)
    return Route(valid, start, end, first, last, v, length, inlet)


def wrist(arm: Arm, flex, deviation):
    path = route(arm, flex, deviation)
    if not path.converged:
        raise SpecError("no free tangent between wrist guides")
    s, c = math.sin(flex), math.cos(flex)
    df = np.cross((0, -1, 0), path.end)
    dd = np.cross((-s, 0, c), path.end)
    return path.length, np.column_stack([(path.v * d).sum(axis=1) for d in (df, dd)])


def compliance(arm=None):
    """Drum travel per newton, estimated per line for Split or via both idler legs."""
    if arm and arm.split.enabled:
        return arm.split.line_compliance  # assumed whole-path compliance
    return 4 / catalog.load().idler_spring.rate


def limits(arm):
    """Tension interval for each of the six lines, drive and any installed idler stops."""
    capacity = 2 * arm.motors["sts3215"].continuous / np.array(arm.bank.pitches)
    if arm.split.enabled:
        return arm.split.minimum_tension, capacity
    # Two near-parallel legs load the moving idler. Nominal static limits.
    guide = arm.bank.guide
    rate = catalog.load().idler_spring.rate / 2
    preload, travel = guide.preload, guide.travel
    return rate * preload, np.minimum(capacity, rate * (preload + travel))


def pulls(arm: Arm, flex, deviation, openings, torque=(0.0, 0.0)):
    """Signed take-up from wrist neutral and fingers open, and wrist tensions.

    A pull shortens a line. Solve -Jᵀ T = torque with prescribed mean tension.
    openings gives thumb opening, pair opening and one-sided splay.
    Finger lines run in constant-length housings between fixed seats.
    """
    if arm.bank.count != len(CHANNELS) or len(openings) != len(DIGITS):
        raise SpecError("tripod requires six pullers and three hand commands")
    t = arm.tripod
    lo, hi = map(math.radians, arm.fingers.curl_range)
    if not (
        max(abs(flex), abs(deviation)) <= math.pi / 2
        and math.dist(project(t, flex, deviation), (flex, deviation)) <= 1e-7
        and all(lo - 1e-7 <= a <= hi + 1e-7 for a in openings[:2])
        and 0 <= openings[2] <= math.radians(arm.fingers.splay) + 1e-7
    ):
        raise SpecError("outside tripod joint limits")
    length, jac = wrist(arm, flex, deviation)
    total = 3 * t.pretension
    if t.wide:
        from robot.arm import wide_wrist

        _, limit, bias = wide_wrist.capacity(
            arm, route(arm, flex, deviation), math.hypot(*torque)
        )
        if limit < max(t.test_torque, math.hypot(*torque)):
            raise SpecError("insufficient torque with wide wrist friction allowance")
        total = sum(bias)
    tension = np.linalg.solve(np.vstack((-jac.T, np.ones(3))), [*torque, total])
    lower, upper = limits(arm)
    if not np.all((tension > lower) & (tension < upper[::2])):
        raise SpecError("wrist tension outside operating limits")
    line = np.empty(6)
    line[::2] = route(arm, 0, 0).length - length
    if arm.integrated:
        fin = arm.ribbed
        if min(openings[:2]) < fin.pinch - 1e-7 or openings[2]:
            raise SpecError("outside paddle limits")
        line[1::2] = fin.pitch * np.array(
            [fin.s.hi - openings[0], 0, fin.s.hi - openings[1]]
        )
        return line, tension
    drive = grasp.Drive(arm)
    line[1::2] = drive.travel(drive.pose(*openings))[FINGER_ORDER]
    return line, tension


def assembly(arm: Arm, closed=True, *, attached=True, reference=False, cameras=True):
    """Replace the old pitch/roll and mirrored claw downstream of the yoke."""
    if not arm.bank.enabled or arm.bank.count != 6:
        raise SpecError("tripod needs an enabled six-station bank")
    t = arm.tripod
    bodies, hinges = parts.assembly(arm, closed, mounted=True)
    del bodies["jaw"], bodies["opposite"]
    fore = bodies["forearm"]
    fore[:] = [s for s in fore if not s.name.startswith("yoke_")]
    distribution.adapt(arm, fore)
    palm = []
    bodies["carrier"] = cardan.install(arm, fore, palm)
    distribution.plate(arm, fore, palm, eyes(arm), tool.pattern(arm.tripod))
    for i, point in enumerate(eyes(arm)):
        palm.extend(fairlead.anchor(arm, i, point, route(arm, 0, 0).v[i]))
    if reference or not attached:
        palm.extend(bowden.sockets(arm))
    palm.extend(tool.receiver(arm))
    bodies["hand"] = palm
    wrist = arm.index["wrist_flex"]
    pitch, side = t.axis_limits
    distal = [
        replace(hinges[wrist], range=(-pitch, pitch)),
        Hinge(
            "wrist_deviation",
            "carrier",
            "hand",
            (0, 0, 1),
            (0, 0, 0),
            range=(-side, side),
            driven=True,
        ),
    ]
    if attached:
        if reference:
            palm.extend(tool.fasteners(arm))
            hand.digits(arm, bodies, distal)
        elif arm.integrated:
            palm.extend(tool.fasteners(arm, arm.fingers.plate))
            palm.extend(bowden.sockets(arm, jointed=True))
        else:
            fingers.install(arm, bodies, distal)
    else:
        palm.extend(tool.parked(arm))
    if cameras and arm.split.enabled and attached and not reference:
        from robot.arm.vision import install

        pinch = None
        if arm.integrated:
            from robot.arm.paddle.installed import pinch_point

            pinch = pinch_point(arm)
        install.fit(arm, bodies, distal, pinch=pinch)
    if arm.integrated and attached and not reference:
        from robot.arm.paddle import installed

        installed.fit(arm, bodies, distal)
    hinges[wrist : arm.index["gripper"] + 2] = distal
    if "bank" in bodies:
        bodies["bank"] = bodies.pop("bank")
    return bodies, hinges
