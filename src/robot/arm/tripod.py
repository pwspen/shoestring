"""Six pullers. Three parallel wrist tendons at neutral, one curl per digit.

The attachment holes and inverse kinematics use the same end points. Free
lengths exclude constant routing and spring compression. Radians and metres.
"""

import math
from dataclasses import dataclass, replace
from functools import lru_cache

import numpy as np

from robot.arm import bowden, catalog, distribution, fairlead, hand, hubs, parts, tool
from robot.arm.solid import Hinge, Solid, with_mass
from robot.arm.spec import Arm, SpecError

DIGITS = hand.DIGITS
CHANNELS = ("wrist_A", "thumb", "wrist_B", "middle", "wrist_C", "index")
FINGER_ORDER = [DIGITS.index(name) for name in CHANNELS[1::2]]


def eyes(arm: Arm):
    return _eyes(arm.tripod)


def _eyes(t):
    # Station one points up, with positive bank angle towards forearm +Y.
    return [
        (t.radius * math.sin(a), t.radius * math.cos(a))
        for a in (0, math.tau / 3, 2 * math.tau / 3)
    ]


def project(t, pitch, side):
    """Closest pointing direction on the command cone, preserving azimuth (radians)."""
    angle = math.radians(t.tilt)
    forward = math.cos(pitch) * math.cos(side)
    if forward >= math.cos(angle) - 1e-12:
        return pitch, side
    y, z = math.sin(side), math.sin(pitch) * math.cos(side)
    scale = math.sin(angle) / math.hypot(y, z)
    return math.atan2(z * scale, math.cos(angle)), math.asin(y * scale)


@dataclass(frozen=True)
class Route:
    """Two circular contacts separated by a straight span with unit tangent v."""

    converged: bool
    start: np.ndarray
    end: np.ndarray
    first: np.ndarray
    last: np.ndarray
    v: np.ndarray
    length: np.ndarray
    reach: np.ndarray
    inlet: np.ndarray
    outlet: np.ndarray

    def paths(self, radius):
        if not self.converged:
            # Overshoot can leave too little space for the two bends. Show
            # the chord in diagnostics and reject it for loads and clearance.
            return np.stack((self.start, self.end), axis=1)

        def arc(start, u, v, angle):
            # tan(theta/2) * (u + v) is the displacement divided by R.
            out = []
            for a, b, c, theta in zip(start, u, v, angle[:, 0], strict=True):
                if theta < 1e-6:
                    out.append(a[None, :])
                else:
                    n = (c - b * math.cos(theta)) / math.sin(theta)
                    phi = np.linspace(0, theta, 13)[:, None]
                    out.append(a + radius * (np.sin(phi) * b + (1 - np.cos(phi)) * n))
            return out

        front = arc(self.start, self.inlet, self.v, self.first)
        rear = arc(self.end, -self.outlet, -self.v, self.last)
        return [np.vstack((a, b[::-1])) for a, b in zip(front, rear, strict=True)]


def route(arm, pitch, side):
    return _route(arm.tripod, pitch, side)


@lru_cache(maxsize=32)
def _route(t, pitch, side):
    # Matching R bends at the exit and knot cup. Solve their shared free
    # tangent, then take moments about its contact on the moving guide.
    points = _eyes(t)
    start = np.column_stack((np.full(3, -t.guide), points))
    rot = bowden.rotation(pitch, side)
    end = np.column_stack((np.full(3, t.anchor), points)) @ rot.T
    inlet = np.array([fairlead.direction(t, p) for p in points])
    outlet = np.tile(rot[:, 0], (3, 1))
    delta = end - start

    def norm(v):
        return np.linalg.norm(v, axis=1, keepdims=True)

    v = delta / norm(delta)
    for _ in range(40):
        a = norm(v - inlet) / norm(v + inlet)
        b = norm(v - outlet) / norm(v + outlet)
        free = delta - t.cord_bend * (a * (v + inlet) + b * (v + outlet))
        direction = free / norm(free)
        error = np.max(abs(direction - v))
        if error < 1e-12:
            break
        v = direction
    first, last = 2 * np.arctan(a), 2 * np.arctan(b)
    length = (norm(free) + t.cord_bend * (first + last))[:, 0]
    reach = end - t.cord_bend * b * (outlet + v)
    return Route(error < 1e-8, start, end, first, last, v, length, reach, inlet, outlet)


def wrist(arm: Arm, flex, deviation):
    path = route(arm, flex, deviation)
    if not path.converged:
        raise SpecError("no free tangent between wrist guides")
    s, c = math.sin(flex), math.cos(flex)
    df = np.cross((0, -1, 0), path.reach)
    dd = np.cross((-s, 0, c), path.reach)
    return path.length, np.column_stack([(path.v * d).sum(axis=1) for d in (df, dd)])


def compliance():
    """Drum travel per newton of line force, both moving-idler legs included."""
    return 4 / catalog.load().idler_spring.rate


def limits(arm):
    """Tension interval for each of the six lines, spring stops and drive combined."""
    # Two near-parallel legs load the moving idler. Nominal static limits.
    guide = arm.bank.guide
    rate = catalog.load().idler_spring.rate / 2
    preload, travel = guide.preload, guide.travel
    capacity = 2 * arm.motors["sts3215"].continuous / np.array(arm.bank.pitches)
    return rate * preload, np.minimum(capacity, rate * (preload + travel))


def pulls(arm: Arm, flex, deviation, openings, torque=(0.0, 0.0)):
    """Signed take-up from wrist neutral and fingers open, and wrist tensions.

    A pull shortens a line. Solve -Jᵀ T = torque with prescribed mean tension.
    Finger lines run in constant-length housings between fixed seats.
    """
    if arm.bank.count != len(CHANNELS) or len(openings) != len(DIGITS):
        raise SpecError("tripod requires six pullers and three finger angles")
    t = arm.tripod
    angle = math.radians(t.tilt)
    lo, hi = map(math.radians, t.finger_range)
    if not (
        abs(flex) <= angle + 1e-7
        and abs(deviation) <= angle + 1e-7
        and math.cos(flex) * math.cos(deviation) >= math.cos(angle) - 1e-7
        and all(lo - 1e-7 <= a <= hi + 1e-7 for a in openings)
    ):
        raise SpecError("outside tripod joint limits")
    length, jac = wrist(arm, flex, deviation)
    tension = np.linalg.solve(
        np.vstack((-jac.T, np.ones(3))), [*torque, 3 * t.pretension]
    )
    lower, upper = limits(arm)
    if not np.all((tension > lower) & (tension < upper[::2])):
        raise SpecError("wrist tension outside sensing or continuous torque range")
    line = np.empty(6)
    line[::2] = route(arm, 0, 0).length - length
    line[1::2] = t.finger_radius * (hi - np.asarray(openings)[FINGER_ORDER])
    return line, tension


def assembly(arm: Arm, closed=True, *, attached=True):
    """Replace the old pitch/roll and mirrored claw downstream of the yoke."""
    if not arm.bank.enabled or arm.bank.count != 6:
        raise SpecError("tripod needs an enabled six-station bank")
    t = arm.tripod
    bodies, hinges = parts.assembly(arm, closed, mounted=True)
    del bodies["jaw"], bodies["opposite"]
    fore = bodies["forearm"]
    fore[:] = [s for s in fore if s.name != "yoke_hardware"]
    x = arm.links["forearm"].length
    distribution.adapt(arm, fore)
    metal = arm.materials["steel"].density
    bearing = catalog.load().bearings["625"]
    half = t.cross / 2
    pin = bearing.bore / 2
    outer = arm.tube.outer / 2 + hubs.layout(arm).t
    for sign in (-1, 1):
        fore.append(
            with_mass(
                Solid(
                    f"pitch_race{sign}",
                    "tube",
                    (bearing.outer / 2, pin, bearing.width),
                    (x, sign * (outer - bearing.width / 2), 0),
                    "y",
                    "steel",
                    metal,
                ),
                bearing.mass,
            )
        )
    if t.embed <= 0 or half - t.embed <= pin:
        raise SpecError("trunnion sockets meet pitch pin")
    cross = Solid(
        "cross",
        "box",
        (t.cross,) * 3,
        (0, 0, 0),
        "y",
        "aluminium",
        arm.materials["aluminium"].density,
        cross_holes=((0, 0, pin),),
        end_bores=(pin, t.embed),
    )
    bodies["carrier"] = [
        cross,
        Solid(
            "pitch_pin", "cylinder", (pin, 2 * outer, 0), (0, 0, 0), "y", "steel", metal
        ),
    ]
    palm = []
    carrier = bodies["carrier"]
    hand.reader(
        arm,
        "wrist_pitch",
        (x, outer, 0),
        (0, outer, 0),
        carrier,
        fore,
        bearing.outer / 2,
        "y",
    )
    end = half + t.clearance + t.web
    for sign in (-1, 1):
        h = end - half + t.embed
        carrier.append(
            Solid(
                f"trunnion{sign}",
                "cylinder",
                (pin, h, 0),
                (0, 0, sign * (end - h / 2)),
                "z",
                "steel",
                metal,
            )
        )
    hand.reader(
        arm, "wrist_yaw", (0, 0, end), (0, 0, end), carrier, palm, t.magnet[0] / 2, "z"
    )
    distribution.plates(arm, fore, palm, eyes(arm), tool.pattern(arm.tripod))
    palm.extend(bowden.sockets(arm))
    palm.extend(tool.receiver(arm))
    bodies["hand"] = palm
    wrist = arm.index["wrist_flex"]
    distal = [
        replace(hinges[wrist], range=(-t.tilt, t.tilt)),
        Hinge(
            "wrist_deviation",
            "carrier",
            "hand",
            (0, 0, 1),
            (0, 0, 0),
            range=(-t.tilt, t.tilt),
            driven=True,
        ),
    ]
    if attached:
        palm.extend(tool.fasteners(arm))
        hand.digits(arm, bodies, distal)
    else:
        palm.extend(tool.parked(arm))
    hinges[wrist : arm.index["gripper"] + 2] = distal
    return bodies, hinges
