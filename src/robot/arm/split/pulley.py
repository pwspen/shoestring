"""External wrist. Sliding V wheels or an ideal gimbal for comparison."""

from dataclasses import dataclass

import numpy as np

from robot.arm import bowden, fairlead, routing, tripod, wide_wrist
from robot.arm.spec import SpecError

X, Y, Z = np.eye(3)
SIGN = np.array([1, -1, -1])[:, None]


@dataclass(frozen=True)
class Route(wide_wrist.Route):
    centre: np.ndarray
    axis: np.ndarray

    def paths(self, r):
        # Use the shared inlet arc, then a planar groove at constant axle station.
        from dataclasses import replace

        direct = replace(self, wrap=np.zeros(3))
        for i, line in enumerate(wide_wrist.Route.paths(direct, r)):
            if self.wrap[i] == 0:
                yield line
                continue
            radial = self.leave[i] - self.centre[i]
            angle = np.linspace(0, self.wrap[i], 25)[:, None]
            arc = (
                self.centre[i]
                + radial * np.cos(angle)
                + np.cross(self.axis[i], radial) * np.sin(angle)
            )
            yield np.vstack((line[:-1], arc, self.end[i]))


def norm(v):
    return np.linalg.norm(v, axis=1, keepdims=True)


def route(arm, p, d, *, swivel=False):
    t, s = arm.tripod, arm.split
    r = s.sheave
    start = np.column_stack(
        ([s.top[0], s.lower[0], s.lower[0]], routing.outlets(arm)[:3])
    )
    rot = bowden.rotation(p, d)
    end = (
        np.column_stack(
            (np.full(3, t.anchor + t.plate + fairlead.rise(t)), tripod.eyes(arm))
        )
        @ rot.T
    )
    c = np.array([s.top, s.lower, s.lower])[:, [1, 0, 2]]
    c[:, 1] = start[:, 1]
    a = start
    for _ in range(24):
        axis = SIGN * Y
        if swivel:
            normal = np.cross(a - c, end - c)
            axis = np.where(normal[:, 1:2] * SIGN < 0, -normal, normal) / np.maximum(
                norm(normal), 1e-15
            )

        def project(vec, axis=axis):
            return vec - axis * (vec * axis).sum(axis=1, keepdims=True)

        head, tail = project(c - a), project(end - c)
        h, k = norm(head), norm(tail)
        if np.any(np.minimum(h, k) <= r):
            raise SpecError("endpoint inside wrist wheel")
        lead, run = np.sqrt(h * h - r * r), np.sqrt(k * k - r * r)
        u = (lead * head - r * np.cross(axis, head)) / (h * h)
        radial = np.cross(u, axis)
        along = (tail * u).sum(axis=1, keepdims=True)
        out = (tail * radial).sum(axis=1, keepdims=True)
        wrap = np.where(
            (along > 0) & (out < r), np.arctan2(along, out) - np.arccos(r / k), 0
        )
        contact = wrap > 0
        centre = c.copy()
        if not swivel:
            # Equal fleet on each free span balances axial forces. No lateral
            # walk within the groove, unlike a helix around a long sleeve.
            centre[:, 1] = (a[:, 1:2] + (end - a)[:, 1:2] * lead / (lead + run)).ravel()
        q = centre + r * radial
        exit_point = centre + r * (radial * np.cos(wrap) + u * np.sin(wrap))
        first = np.where(contact, q, end) - a
        last = end - np.where(contact, exit_point, a)
        enter = first / norm(first)
        turn = np.arctan2(norm(enter[:, 1:]), enter[:, :1])
        point = start + t.cord_bend * np.column_stack(
            (np.sin(turn), enter[:, 1:] * np.tan(turn / 2))
        )
        if np.max(abs(point - a)) < 1e-12:
            break
        a = point
    else:
        raise SpecError("no tangent at wrist wheel")
    length = (
        norm(first) + np.where(contact, r * wrap + norm(last), 0) + t.cord_bend * turn
    )
    v = last / norm(last)
    axes = np.stack((-Y, rot[:, 2]), axis=1)
    return Route(
        start,
        turn.ravel(),
        enter,
        q,
        wrap.ravel(),
        length.ravel(),
        end,
        v,
        np.cross(end, v) @ axes,
        centre,
        axis,
    )


def bounds(arm):
    half, inner, outer = arm.split.bars
    wall = arm.tripod.web
    return (
        (-half + wall, half - wall),
        (inner + wall, outer - wall),
        (-outer + wall, -inner - wall),
    )


def margin(arm, path):
    edge = np.inf
    for i, (lo, hi) in enumerate(bounds(arm)):
        if path.wrap[i] > 0:
            y = path.centre[i, 1]
            edge = min(edge, y - lo, hi - y)
    return edge - arm.split.wheel_width / 2


def translations(arm, p, d):
    """Move loaded wheels along Y. Unloaded wheels park at their neutral station."""
    neutral = route(arm, 0, 0)
    path = route(arm, p, d)
    return {
        f"wrist_wheel{i}": path.centre[i] - neutral.centre[i]
        for i in range(3)
        if path.wrap[i] > 0
    }
