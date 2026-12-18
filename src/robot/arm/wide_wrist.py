"""Trial wide travel wrist. Free tangents, rounded cap exits and transverse pins."""

import math
from dataclasses import dataclass, replace

import numpy as np

from robot.arm import bowden, fairlead, routing, tripod
from robot.arm.spec import SpecError


def candidate(arm):
    w = arm.wide_wrist
    t = arm.tripod
    return replace(
        arm,
        tripod=replace(
            t,
            radius=w.radius,
            rim=w.rim,
            key_seat=w.seat,
            wide=w,
            housing=w.housing,
            loop_clock=(*t.loop_clock[:2], w.loop_clock),
            loop_bias=(*t.loop_bias[:2], w.loop_bias),
            loop_ratio=(*t.loop_ratio[:2], w.loop_ratio),
            loop_lead=(*t.loop_lead[:2], w.loop_lead),
        ),
    )


def poses(w, steps):
    """Sample the centre and both signs of the tapered pitch/deviation envelope."""
    for x in np.linspace(-1, 1, 2 * steps + 1):
        side = w.side * (1 - abs(x) ** w.exponent) ** (1 / w.exponent)
        for d in np.linspace(-side, side, 5) if side else [0]:
            yield math.radians(x * w.pitch), math.radians(d)


@dataclass(frozen=True)
class Route:
    start: np.ndarray
    turn: np.ndarray
    enter: np.ndarray
    leave: np.ndarray
    wrap: np.ndarray
    length: np.ndarray
    end: np.ndarray
    v: np.ndarray
    jac: np.ndarray

    @property
    def converged(self):
        return True  # route raises on a missing tangent

    def paths(self, r):
        for i, sign in enumerate((1, -1, -1)):
            a, b = self.start[i], self.end[i]
            u = self.enter[i]
            theta = self.turn[i]
            points = [a]
            if theta > 1e-9:
                n = np.array([0, *u[1:]]) / math.sin(theta)
                phi = np.linspace(0, theta, 17)[1:, None]
                points.extend(a + r * (np.sin(phi) * bowden.X + (1 - np.cos(phi)) * n))
            if self.wrap[i] > 1e-9:
                # Unroll the cylinder. The cord follows a helix at constant fleet.
                beta = math.atan2(sign * u[2], u[0])
                v = np.linspace(0, self.wrap[i], 25)[:, None]
                q = self.leave[i]
                fleet = u[1] / math.hypot(u[0], u[2])
                points.extend(
                    q
                    + r
                    * np.column_stack(
                        (
                            np.sin(beta) - np.sin(beta - v),
                            fleet * v,
                            sign * (np.cos(beta - v) - np.cos(beta)),
                        )
                    )
                )
            yield np.vstack((points, b))


def spans(arm, a, b, bars):
    """Solve each developed XZ path, then distribute lateral travel by length."""
    r = arm.tripod.cord_bend
    w = arm.wide_wrist
    _, x, z = np.array([w.top, w.lower, w.lower]).T
    sign = np.array([1, -1, -1])
    dx = x - a[:, 0]
    dz = sign * (z - a[:, 2])
    h = np.hypot(dx, dz)
    bx = b[:, 0] - x
    bz = sign * (b[:, 2] - z)
    k = np.hypot(bx, bz)
    if np.any(np.minimum(h, k) <= r):
        raise SpecError("cord endpoint inside pitch cylinder")
    u = np.arctan2(dz, dx) + np.arcsin(r / h)
    along = bx * np.cos(u) + bz * np.sin(u)
    normal = bz * np.cos(u) - bx * np.sin(u)
    contact = bars & (along > 0) & (normal < r)
    bend = np.where(contact, np.arctan2(along, normal) - np.arccos(r / k), 0.0)
    direct = np.arctan2(sign * (b[:, 2] - a[:, 2]), b[:, 0] - a[:, 0])
    u = np.where(contact, u, direct)
    lead = np.sqrt(h * h - r * r)
    span = np.where(
        contact,
        lead + r * bend + np.sqrt(k * k - r * r),
        np.hypot(b[:, 0] - a[:, 0], b[:, 2] - a[:, 2]),
    )
    dy = b[:, 1] - a[:, 1]
    length = np.hypot(span, dy)

    def direction(angle):
        return (
            np.column_stack((span * np.cos(angle), dy, sign * span * np.sin(angle)))
            / length[:, None]
        )

    v = direction(u)
    return length, v, direction(u - bend), bend, a + v * (lead * length / span)[:, None]


def route(arm, p, d, *, bars=True):
    """Iterate the tangent shared by a flared inlet and an optional pin."""
    t, w = arm.tripod, arm.wide_wrist
    r = t.cord_bend
    start = np.column_stack(
        ([w.top[0], w.lower[0], w.lower[0]], routing.outlets(arm)[:3])
    )
    rot = bowden.rotation(p, d)
    end = (
        np.column_stack(
            (np.full(3, t.anchor + t.plate + fairlead.rise(t)), tripod.eyes(arm))
        )
        @ rot.T
    )
    a = start
    for _ in range(24):
        length, u, v, bend, q = spans(arm, a, end, bars)
        transverse = np.linalg.norm(u[:, 1:], axis=1)
        turn = np.arctan2(transverse, u[:, 0])
        # (1-cos theta)/sin theta = tan(theta/2)
        point = start + r * np.column_stack(
            (transverse, u[:, 1:] * np.tan(turn[:, None] / 2))
        )
        if np.max(abs(point - a)) < 1e-12:
            break
        a = point
    else:
        raise SpecError("no common tangent at wide wrist exit")
    axes = np.stack((-bowden.Y, rot[:, 2]), axis=1)
    return Route(
        start, turn, u, q, bend, length + r * turn, end, v, np.cross(end, v) @ axes
    )


def capacity(arm, path, required=0):
    """Torque disk with fixed mean tension, and with pose-dependent preload."""
    t = arm.tripod
    low, high = tripod.limits(arm)
    factor = np.exp(t.friction * (path.turn + path.wrap))
    lo, hi = low * factor, high[::2] / factor
    inv = np.linalg.inv(np.vstack((-path.jac.T, np.ones(3))))
    unit = inv[:, 2]
    gain = np.linalg.norm(inv[:, :2], axis=1)
    fixed = unit * 3 * t.pretension
    disk = np.min(np.minimum(fixed - lo, hi - fixed) / gain)
    # A positive null vector permits one bias for every torque in the disk.
    if min(unit) <= 0:
        return disk, disk, fixed
    # Intersect lower/upper preload intervals, one pair for every two lines.
    upper, lower, slope = hi / unit, lo / unit, gain / unit
    best = np.min((upper[:, None] - lower) / (slope[:, None] + slope))
    target = max(t.test_torque, required)
    total = max(3 * t.pretension, max(lower + target * slope))
    total = min(total, min(upper - target * slope))
    return disk, best, total * unit
