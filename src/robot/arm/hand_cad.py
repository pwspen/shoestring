"""Editable sections of the installed ribbed tool. Dimensions in mm."""

import itertools

import numpy as np

from robot.arm import tool
from robot.arm.features import Body, X, Z
from robot.arm.paddle import geometry, installed


def profiles(shape, level=0):
    """Recover planar outlines away from bores, removing collinear triangle edges."""
    section = shape.slice(level).simplify(0.000015)

    def area(points):
        x, y = points.T
        return abs(x @ np.roll(y, 1) - y @ np.roll(x, 1))

    return sorted(section.to_polygons(), key=area, reverse=True)


def frame(body, s, parts):
    p, f = s.p, s.f
    end = s.face + f.plate
    span = s.rail_z + p.rail / 2
    body.box(
        "plate",
        [(end + s.face) * 500, 0, 0],
        [f.plate * 1000, 2000 * (f.offset + p.drum + p.return_band[0]), 2000 * span],
    )
    for i, hole in enumerate(tool.pattern(s.arm.tripod)):
        body.cylinder(
            f"tool {i}",
            np.array([s.face - f.plate, *hole.at]) * 1000,
            hole.diameter * 500,
            3000 * f.plate,
            X,
            True,
        )
    for side in (-1, 1):
        y = side * f.offset
        for sign in (-1, 1):
            z = s.rail_z * sign
            center = np.array([(end + s.pin) / 2, y, z])
            body.box(
                f"rail {side} {sign}",
                center * 1000,
                np.array([s.pin - end, 2 * p.drum, p.rail]) * 1000,
            )
            # The plate contains the rear semicircle and the rail contains
            # the post land. Only the exposed end adds material.
            body.cylinder(
                f"end {side} {sign}",
                np.array([s.pin, y, z - p.rail / 2]) * 1000,
                p.drum * 1000,
                p.rail * 1000,
            )
        body.cylinder(
            f"axle {side}",
            [s.pin * 1000, y * 1000, -2000 * span],
            (f.pin / 2 + s.arm.tripod.running) * 1000,
            4000 * span,
            cut=True,
        )
        body.cylinder(
            f"post {side}",
            np.array([p.seat, side * s.anchor_y, -s.rail_z]) * 1000,
            p.rail * 500,
            s.rail_z * 2000,
        )
    body.extrude(
        "palm seat",
        profiles(geometry.palm(s))[0] * 1000,
        -p.cup[2] * 1000,
        p.cup[2] * 2000,
        "cut",
    )
    for i, cut in enumerate(installed.reliefs(s.arm, parts)):
        lo, hi = np.array(cut.bounding_box()).reshape(2, 3)
        if lo[2] >= span or hi[2] <= -span:
            continue
        if hi[0] > end:
            # Project only the material shared with the socket. The full
            # housing silhouette would sever the rail from the back plate.
            overlap = max(
                (geometry.frame(s) ^ cut).decompose(), key=lambda piece: piece.volume()
            )
            bottom, top = overlap.bounding_box()[2::3]
            levels = np.linspace(bottom, top, 7)
            for j, (a, b) in enumerate(itertools.pairwise(levels)):
                layer = overlap.trim_by_plane(Z, a).trim_by_plane(-Z, -b)
                loops = layer.project().offset(0.00004).simplify(0.00003).to_polygons()
                for k, profile in enumerate(loops):
                    body.extrude(
                        f"socket {i} {j} {k}",
                        profile * 1000,
                        a * 1000 - 0.01,
                        (b - a) * 1000 + 0.02,
                        "cut",
                    )
        else:
            body.box(f"knot {i}", (hi + lo) * 500, (hi - lo) * 1000, True)


def braid(fin, lane, bore=False):
    pts = fin.route
    if bore:
        pts = np.vstack([pts, pts[-1] + X * fin.r.window[0] / 2])
    # Short sections either side of the bend constrain spline tangents.
    line = np.vstack(
        [
            np.linspace(pts[0], pts[1], 9)[:-1],
            pts[1:26:4],
            np.linspace(pts[25], pts[-1], 12)[1:],
        ]
    )
    if lane:
        line[:, 1] *= -1
    return 1000 * (line + Z * lane * fin.s.f.lane)


def finger(body, fin, pair):
    s = fin.s
    p, f = s.p, s.f
    half = f.radius + pair * f.lane
    body.box(
        "saddle", X * p.heel * 500, np.array([p.heel, p.lateral[1], 2 * half]) * 1000
    )
    body.cylinder("drum seat", -Z * half * 2000, p.drum * 1000, 4000 * half, cut=True)
    # Section the fin beyond the narrower lateral flexure and the cord drill.
    shape = fin.shapes[pair]
    depth = shape.bounding_box()[5]
    section = profiles(shape, depth * 0.8)
    if pair:
        # Restore the tangent at the end of the thin web after polygon simplification.
        edge = section[0][:, 0]
        edge[edge < s.split_end + 0.000015] = s.split_end
    floor = -fin.offset + fin.bore + s.arm.tripod.clearance
    for lane in [1, -1] if pair else [0]:
        sign = -1 if pair else 1
        width = p.lateral[2] if pair else p.flex[2]
        body.box(
            f"flexure {lane}",
            np.array(
                [
                    (p.heel + s.split_end) / 2,
                    sign * (floor + p.lateral[1] / 2) / 2,
                    lane * f.lane,
                ]
            )
            * 1000,
            np.array([p.lateral[0], p.lateral[1] / 2 - floor, width]) * 1000,
        )
        low, high = shape.bounding_box()[2], depth
        if lane < 0:
            low, high = -high, -low
        for i, profile in enumerate(section):
            body.extrude(
                f"rib {lane} {i}",
                profile * [1000, sign * 1000],
                (low + lane * f.lane) * 1000,
                (high - low) * 1000,
                "cut" if i else None,
            )
        body.pipe(f"channel {lane}", braid(fin, lane, True), fin.bore * 2000, True)


def parts(arm, key, name, origin, fixed):
    fin = arm.ribbed
    s = fin.s
    body = Body(name, origin)
    pair = key.startswith("fork")
    if key == "frame":
        frame(body, s, fixed)
    elif key == "palm":
        depth = s.p.cup[2] * 1000
        body.extrude("cup", profiles(geometry.palm(s))[0] * 1000, -depth, 2 * depth)
    elif key.endswith("return"):
        shape = next(
            shape for _, k, shape, _, _ in installed.returns(s, fin.pinch) if k == key
        )
        for i, band in enumerate(shape.decompose()):
            lo, hi = band.bounding_box()[2::3]
            wrap = Body(f"{name} {i}", origin)
            wrap.extrude(
                "band",
                profiles(band, (lo + hi) / 2)[0] * 1000,
                lo * 1000,
                (hi - lo) * 1000,
            )
            yield wrap
        return
    elif key.endswith("axle"):
        half = (s.rail_z + s.p.rail / 2) * 1000
        body.cylinder(
            "pin",
            [1000 * s.pin, (-1 if pair else 1) * s.f.offset * 1000, -half],
            500 * s.f.pin,
            2 * half,
        )
    elif key.endswith("drum"):
        half = (s.f.radius + pair * s.f.lane) * 1000
        body.cylinder("pivot", -Z * half, s.p.drum * 1000, 2 * half)
        body.cylinder(
            "bore",
            -Z * (half + 1),
            (s.f.pin / 2 + arm.tripod.running) * 1000,
            2 * half + 2,
            cut=True,
        )
    elif key.endswith("TPU"):
        finger(body, fin, pair)
    else:
        line = braid(fin, int(key.split()[1]))
        if key.endswith("braid"):
            body.pipe("line", line, 1000 * arm.tendon.line)
        elif key.endswith("stop envelope"):
            body.cylinder("stop", line[-1], fin.stop * 1000, fin.stop * 2000, X)
        else:
            raise ValueError(key)
    yield body
