"""Kinematic screens and sliding-friction sensitivity, independent of Newton."""

from math import degrees, exp, radians

import numpy as np
import shapely as sh

from robot.arm import bowden, tripod, wide_wrist
from robot.arm.finger.geometry import Fixture
from robot.arm.finger.mechanics import rotation, spring


def cases(r):
    return {
        "open": (r.first, 0),
        "pinch": (0, radians(r.arm.fingers.bend)),
        "root blocked open": (r.first, r.limit),
        "tip blocked straight": (r.last, 0),
        "fist": (r.last, r.limit),
    }


def springs(r):
    f, t = r.arm.fingers, r.arm.finger_trial
    rows = []
    for label, n, old in (
        ("current", 1, True),
        ("single", 1, False),
        ("paired", 2, False),
    ):
        for distal in (False, True):
            s = spring(r.arm, distal, n, original=old)
            bay = t.bay if n == 2 else f.pocket
            rows.append(
                {
                    "layout": label,
                    "joint": "bend" if distal else "root",
                    "wire_mm": s.wire * 1000,
                    "free_OD_mm": (s.mean + s.wire) * 1000,
                    "turns": s.turns,
                    "preload_deg": degrees(s.preload / s.rate),
                    "stroke_deg": degrees(s.stroke),
                    "pack_mm": s.pack * 1000,
                    "spare_mm": (bay - s.pack) * 1000,
                    "peak_MPa": s.stress / 1e6,
                }
            )
    return rows


def grid(r):
    return (
        np.linspace(r.first, r.last, 1 + round(degrees(r.last - r.first))),
        np.linspace(0, r.limit, 1 + round(degrees(r.limit))),
    )


def sweep(r):
    """Factor the planar grid into two joint sweeps in the proximal frame."""
    f, t = r.arm.fingers, r.arm.finger_trial
    fixture = Fixture(r)
    root, bend = grid(r)

    # Each moving end carries a saddle and a drilled block. Check against
    # the opposite end over the Cartesian product and the local guides.
    def end(q, sign):
        x = 0 if sign < 0 else f.proximal
        rot = rotation(q)
        far = r.base if sign < 0 else f.distal
        near = sign * fixture.land
        w = f.strut / 2 if sign < 0 else t.anchor
        box = np.array([[near, -w], [near, w], [far, w], [far, -w]]) @ rot.T + [x, 0]
        centre = rot @ [sign * r.x, r.y] + [x, 0]
        return sh.union(
            sh.Polygon(box), sh.Point(centre).buffer(r.r + fixture.line, quad_segs=64)
        )

    left = np.array([end(-q, -1) for q in root])
    right = np.array([end(b, 1) for b in bend])
    remote = sh.distance(left[:, None], right).min()
    gaps = {
        "opposite end envelopes": float(remote),
        "post to circular cheek": np.hypot(r.x, r.y) - t.post - t.cheek,
        "cord to cheek": fixture.h - fixture.line,
        "cord to tunnel": fixture.c,
    }
    for key, angles in (("root", root), ("bend", bend)):
        s = spring(r.arm, key == "bend", 2)
        angles[-1]
        # The swept outer line radius around each reverse saddle is r + line/2.
        distance = min(
            np.linalg.norm(rotation(q) @ [r.x, r.y] - [-r.x, r.y]) for q in angles
        )
        gaps[key + " saddle envelopes"] = distance - 2 * (r.r + fixture.line)
        gaps[key + " wire to boss"] = (s.diameter(s.stroke) - s.wire) / 2 - t.boss
        gaps[key + " pitch spare"] = (t.bay - s.wire - 2 * fixture.c) / s.wound(
            s.stroke
        ) - s.wire
        gaps[key + " coil to stop"] = (
            t.stop - t.dowel / 2 - (s.diameter(0) + s.wire) / 2
        )
        gaps[key + " slot rim"] = t.cheek - t.stop - t.dowel / 2 - fixture.c
    return len(root) * len(bend), {k: float(v * 1000) for k, v in gaps.items()}


def housing(arm):
    maximum = np.zeros(3)
    for p, d in wide_wrist.poses(arm.wide_wrist, 20):
        maximum = np.maximum(maximum, bowden.loop(arm, p, d, jointed=True).wrap)
    return np.exp(arm.tripod.friction * maximum)


def loads(r, factors):
    """Conservative upstream demand if the entire run slides at the housing mu."""
    arm = r.arm
    floor, rated = tripod.limits(arm)
    capacity = rated[1::2][tripod.FINGER_ORDER]
    rows = []
    for name, (q, b) in cases(r).items():
        friction = exp(arm.tripod.friction * r.wrap(q, b))
        for i, line in enumerate(("thumb", "pair")):
            torques = []
            for distal, rotation_rad in ((False, q - r.first), (True, b)):
                s = spring(arm, distal, 2, pair=bool(i))
                torques.append(s.preload + s.rate * rotation_rad)
            factor = friction * factors[i]
            demand = max(torques) * (i + 1) * factor / r.r
            release = min(torques) * (i + 1) / factor / r.r
            rows.append(
                {
                    "pose": name,
                    "line": line,
                    "upstream_N": demand,
                    "margin_N": capacity[i] - demand,
                    "release_margin_N": release - floor,
                }
            )
    return rows


def measure(r, q, b):
    def length(a, d):
        return np.linalg.norm(np.diff(r.path(a, d), axis=0), axis=1).sum()

    # Differentiate exact spans to avoid jumps when arc tessellation changes.
    h = 1e-6
    return {
        "travel_mm": 1000 * (r.length(r.first, 0) - r.length(q, b)),
        "path_mm": 1000 * length(q, b),
        "wrap_deg": degrees(r.wrap(q, b)),
        "root_mm": 1000 * (r.length(q - h, b) - r.length(q + h, b)) / (2 * h),
        "bend_mm": 1000 * (r.length(q, b - h) - r.length(q, b + h)) / (2 * h),
    }
