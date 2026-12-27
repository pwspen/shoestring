"""Native features for the installed drive, in bench millimetres."""

from math import pi

import numpy as np
from manifold3d import CrossSection

from robot.arm import bench, encoder_mount, integrated
from robot.arm.features import Body, X, Y, Z
from robot.arm.trio import direct, frame
from robot.arm.trio.layout import TRAVEL, ZERO, P, R, housing, mount_holes


def hull(circles):
    return CrossSection.batch_hull(
        [CrossSection.circle(r, quality=96).translate((x, y)) for x, y, r in circles]
    ).to_polygons()[0]


def table(body):
    p = P.base_depth
    outline = hull(frame.table_lands())
    body.extrude("clamp lands", outline, 0, p)
    body.cylinder("recess", [0, 0, p - 14], 35, 15, cut=True)
    body.box("wire exit", [0, -43, p - 5.5], [18, 48, 13], True)
    for i, (x, y) in enumerate(housing()):
        body.cylinder(f"bolt {i}", [x, y, -1], bench.CLEAR / 2, p + 2, cut=True)
        body.cylinder(f"head {i}", [x, y, -1], 4.5, p - 10, cut=True)


def bridge(body):
    feet = frame.feet()
    body.extrude("deck", hull([(x, y, 6) for x, y in feet]), 20, 4)
    for i, (x, y) in enumerate(feet):
        body.cylinder(f"foot {i}", [x, y, 0], 6, 22)
        body.cylinder(f"bolt {i}", [x, y, -1], bench.CLEAR / 2, 26, cut=True)
    for x, y in frame.tie_slots():
        body.box(f"tie {x} {y}", [x, y, 22.5], [6, 3, 7], True)


def encoder(body):
    for cmd in encoder_mount.carrier(3.2).commands:
        p = cmd["params"]
        cut = p["operation"] == "cut"
        if "corner" in p:
            size = np.array([p["length"], p["width"], p["height"]])
            body.box(p["name"], p["corner"] + size / 2, size, cut)
        else:
            body.cylinder(p["name"], p["base"], p["diameter"] / 2, p["height"], cut=cut)


def mount(body, origin, u, v, depth):
    normal = np.cross(u, v)

    for label, xy, r, start, length in mount_holes(depth):
        for i, (x, y) in enumerate(xy):
            body.cylinder(
                f"{label} {i}",
                origin + x * u + y * v + start * normal,
                r,
                length,
                normal,
                True,
            )


def turret(body):
    # U in the bench YZ plane, clipped to the tangent cheek outline.
    left, right = frame.LEFT, frame.RIGHT
    body.extrude("U", frame.outline(0), -60, 120, u=Y, v=Z)
    w = P.cheek_radius
    cheek = hull([(0, 0, 54), (-w, -P.height, 0.001), (w, -P.height, 0.001)])
    body.extrude("cheeks", cheek, -110, 200, "intersect")
    for s in (-1, 1):
        body.cylinder(
            f"waist {s}",
            [s * (P.waist + P.waist_radius), -100, frame.CENTER],
            P.waist_radius,
            200,
            Y,
            True,
        )
    for side, z in enumerate((left - 11, right)):
        body.cylinder(f"motor {side}", [0, 0, z - 1], 39, 13, cut=True)
        for i, (x, y) in enumerate(housing()):
            body.cylinder(
                f"bolt {side} {i}", [x, y, z - 1], bench.CLEAR / 2, 13, cut=True
            )
    mount(body, np.array([0, -P.height, frame.CENTER]), X, -Z, 35)


def pinion(body, d):
    depth = P.drive_face - P.pinion_back
    body.cylinder("hub", [0, 0, P.pinion_back], d.r, depth)
    body.cylinder("rim", Z * P.pinion_back, d.r + P.groove_wall, -2 * P.pinion_back)
    # Start at the extended pose. The drive link supplies twice the elbow angle.
    phase = np.deg2rad(-2 * ZERO)
    u = np.cos(phase) * X + np.sin(phase) * Y
    mount(body, Z * P.drive_face, -u, np.cross(Z, u), depth)
    reach = 2 * TRAVEL + d.runout(1)
    a, z = d.path(1, 1, np.linspace(-reach, 2 * d.half + reach, 145))
    a += phase
    points = np.column_stack([d.r * np.cos(a), d.r * np.sin(a), z])
    path = body.path("groove", points)
    radial = np.array([np.cos(a[0]), np.sin(a[0]), 0])
    phase = np.linspace(pi / 2, 3 * pi / 2, 18)
    wall = P.groove_wall + 1
    mouth = d.groove + d.flare(1) * wall
    profile = np.column_stack(
        (
            np.r_[wall, d.groove * np.cos(phase), wall],
            np.r_[mouth, d.groove * np.sin(phase), -mouth],
        )
    )
    sketch = body.outline("cutter", profile, points[0], radial, Z)
    body.feature("sweep", "groove", "cut", sketch=sketch, **path)


def part(arm, item, name, origin):
    key = item.name
    lo, hi = np.round(
        np.array([item.visual.vertices.min(0), item.visual.vertices.max(0)]) * 1000, 4
    )
    center = origin + (lo + hi) / 2
    body = Body(name, origin)
    if key.startswith(("bracket ", "collar ", "anchor ", "clamp ")):
        if name.startswith("turret."):
            body = Body(name, origin + arm.trio.height * Z)
        direct.editable(body, arm, key)
    elif key == "table":
        table(body)
    elif key == "turret":
        body = Body(name, origin + P.height * Z, integrated.UPRIGHT)
        turret(body)
    elif key == "pinion":
        body = Body(name, origin, integrated.LINK)
        pinion(body, integrated.drive(arm))
    elif key.startswith(("bearing", "shaft", "shim")):
        body = Body(name, center)
        width = hi[1] - lo[1]
        body.cylinder("stock", -Y * width / 2, (hi[0] - lo[0]) / 2, width, Y)
        if key != "shaft":
            body.cylinder("bore", -Y * (width / 2 + 1), 4, width + 2, Y, True)
    else:
        station, kind = key.split()
        axis = {"pan": Z, "lift": Y, "elbow": -Y}[station]
        if kind == "bridge" and station != "pan":
            axis = -axis
        length = abs(axis) @ (hi - lo)
        rotation = np.column_stack([X, np.cross(axis, X), axis])
        body = Body(name, center - axis * length / 2, rotation)
        if kind == "motor":
            body.cylinder("case", Z * 0, R, frame.BACK - 4.8)
            body.cylinder("boss", Z * (frame.BACK - 5), 25, 5)
        elif kind == "bridge":
            bridge(body)
        elif kind == "encoder":
            encoder(body)
        else:
            raise ValueError(key)
    return body


def tendon(arm, origin):
    points = 1000 * integrated.route(arm, arm.trio.preview_pose[1])
    diameter = integrated.drive(arm).cord
    breaks = np.flatnonzero(np.linalg.norm(np.diff(points, axis=0), axis=1) > 100)
    for i, segment in enumerate(np.split(points, breaks + 1)):
        if i:
            start = points[breaks[i - 1]]
            delta = segment[0] - start
            length = np.linalg.norm(delta)
            body = Body(f"upper_arm.strand {i}", origin)
            body.cylinder("cord", start, diameter / 2, length, delta / length)
            yield body
        body = Body(f"upper_arm.wrap {i}", origin)
        body.pipe(
            "cord",
            segment[np.unique(np.r_[0 : len(segment) : 6, len(segment) - 1])],
            diameter,
        )
        yield body
