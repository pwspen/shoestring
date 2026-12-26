"""Rigid placements and neutral reeving. All dimensions in mm until GLB export."""

from math import degrees, tau

import numpy as np
import trimesh

from robot.arm import bench, encoder_mount

from . import frame, links
from .layout import AXLE, LINE, ZERO, D, L, P, R, box, pin

PETG = "#128580"
DRIVE = "#eb862f"
DARK = "#30394c"
METAL = "#c3cdd7"
CORD = "#ffca42"


def mesh(solid):
    data = solid.to_mesh()
    m = trimesh.Trimesh(data.vert_properties[:, :3], data.tri_verts)
    if not m.is_volume or m.body_count != 1:
        raise ValueError(f"invalid print {solid.bounding_box()}")
    return m


def prints(d, support=None):
    from dataclasses import replace

    from .topology import holes, optimize

    # Hold the reference web constant when comparing offset sockets.
    windows = holes(optimize(replace(d, standoff=0))["selected"])
    return {
        "base": frame.table(),
        "turret": frame.turret(),
        "lift": links.lift(),
        "support": links.support() if support is None else support,
        "pinion": d.pinion(),
        "drum": d.drum(windows),
        "bridge": frame.bridge(),
        "encoder": encoder_mount.carrier(3.2).solid,
    }


def groove_coupon(name, body, d):
    """Cut a sector between the tangent seats, retaining its print orientation."""
    radius = d.r if name == "pinion" else 2 * d.r
    return orient(name, body ^ box(0, -radius, -50, 18, 8, 100))


def nut_coupon(body, d):
    """One side slot from the actual jaw with a flat bed face at the minimum roof."""
    x = P.fore_seat + links.STATIONS[0]
    y = -d.fore_offset - links.PINCH
    sample = body ^ box(x, y - 1, 1, 16, 18, links.BOSS_TOP - 1)
    return orient("drum", sample)


def anchor_coupon(body, d):
    """Both lanes and one full termination with its backing intact."""
    stop = d.anchor(1)
    center = degrees((stop.start + stop.seat[1]) / 2)
    if d.standoff:
        inner = min(33, stop.face - 7)
        window = box((inner + 65) / 2, 0, -26, 65 - inner, 42, 52)
    else:
        window = box(52, 0, -20, 24, 42, 40)
    sector = body.rotate((0, 0, ZERO - center)) ^ window
    return orient("drum", max(sector.decompose(), key=lambda p: p.volume()))


def orient(name, body):
    angles = {
        "drum": (180, 0, 0),
        "turret": (90, 0, 0),
        "base": (0, 0, 0),
        "bridge": (180, 0, 0),
        "encoder": (180, 0, 0),
        "pinion": (180, 0, 0),
        "support": (0, 0, 0),
        "lift": (180, 0, 0),
    }
    part = mesh(body.rotate(angles[name]))
    if np.any(part.extents > P.print_volume):
        raise ValueError(
            f"{name} exceeds A1 mini XYZ {P.print_volume} mm in print orientation: {part.extents}"
        )
    return part.apply_translation(-part.bounds[0])


def route(d, q):
    """Centreline from one stopper to the other, including moving tangencies."""
    halves = []
    for s in (1, -1):
        segments = []
        for wheel, end in ((1, d.half), (2, d.neutral_wrap)):
            start = s * q * (-2 if wheel == 1 else 1)
            angle, z = d.path(
                s, wheel, np.linspace(start, end, 700 if wheel == 1 else 100)
            )
            a = angle + tau * q * 2 / wheel
            segments.append(
                np.column_stack(
                    (
                        (wheel - 1) * d.span + wheel * d.r * np.cos(a),
                        wheel * d.r * np.sin(a),
                        z,
                    )
                )
            )
        stop = d.anchor(s)
        radius, a = stop.seat
        a += tau * q
        tail = [d.span + radius * np.cos(a), radius * np.sin(a), stop.height]
        if d.standoff:
            t = tau * q
            c, sn = np.cos(t), np.sin(t)
            arc = stop.bend(np.linspace(0, np.pi / 2, 49)[1:])
            segments.append(
                arc @ np.array([[c, sn, 0], [-sn, c, 0], [0, 0, 1]]) + [d.span, 0, 0]
            )
        halves.append(np.vstack((segments[0][::-1], *segments[1:], tail)))
    return np.vstack((halves[0][::-1], halves[1][1:]))


def cord_mesh(points, diameter=LINE):
    # A transported radial frame avoids a twist at the two long spans.
    tangent = np.diff(points, axis=0)
    tangent /= np.linalg.norm(tangent, axis=1)[:, None]
    normal = np.cross(
        np.vstack((tangent[0], tangent)) + np.vstack((tangent, tangent[-1])), [0, 0, 1]
    )
    normal /= np.linalg.norm(normal, axis=1)[:, None]
    a = np.arange(10) * tau / 10
    vertices = points[:, None, :] + diameter / 2 * (
        normal[:, None, :] * np.cos(a)[None, :, None]
        + np.sin(a)[None, :, None] * np.array([0, 0, 1])
    )
    i = np.arange(len(points) * 10 - 10)
    j = i + 1 - 10 * (i % 10 == 9)
    k = np.arange(1, 9)
    cap = np.column_stack((k * 0, k, k + 1))
    m = trimesh.Trimesh(
        vertices.reshape(-1, 3),
        np.vstack(
            (
                np.column_stack((i, j, i + 10)),
                np.column_stack((j, j + 10, i + 10)),
                cap,
                cap[:, ::-1] + 10 * (len(points) - 1),
            )
        ),
        process=False,
    )
    m.fix_normals()
    return m


def scene(parts, d, fold, *, flush=True):
    sc = trimesh.Scene()

    def add(name, body, color):
        m = body if isinstance(body, trimesh.Trimesh) else mesh(body)
        m.visual.face_colors = trimesh.visual.color.hex_to_rgba(color)
        sc.add_geometry(m.apply_scale(0.001), node_name=name, geom_name=name)

    def pan(body):
        return body.rotate((-90, 0, 0)).translate((0, -P.height, frame.CENTER))

    def distal(body):
        return body.rotate((0, 0, fold)).translate((D, 0, 0))

    motor = pin(0, 0, -frame.BACK, R, frame.BACK - 4.8) + pin(0, 0, -5, 25, 5)
    for name, place in [
        ("pan", pan),
        ("lift", lambda b: b.translate((0, 0, P.lift_face))),
        ("elbow", lambda b: b.rotate((0, 180, 0)).translate((0, 0, P.drive_face))),
    ]:
        add(name + " motor", place(motor), DARK)
        add(
            name + " encoder",
            place(parts["encoder"].translate((0, 0, -frame.BACK - 9.46))),
            DRIVE,
        )
        if name == "pan":
            rear = parts["bridge"].translate((0, -140, -frame.BACK - P.base_depth))
        else:
            rear = (
                parts["bridge"].rotate((180, 0, 0)).translate((0, 0, -frame.BACK - 11))
            )
        add(name + " bridge", place(rear), PETG)
    add("table", pan(parts["base"].translate((0, 0, -frame.BACK))), DARK)
    add("turret", parts["turret"], PETG)
    add("lift", parts["lift"], PETG)
    add("support", parts["support"].translate((D, 0, 0)), PETG)
    add("pinion", parts["pinion"].rotate((0, 0, 2 * (fold - ZERO))), DRIVE)
    add("drum", distal(parts["drum"]), DRIVE)
    add(
        "shaft",
        pin(
            D,
            0,
            links.BACK if flush else links.BACK - links.OVERHANG,
            AXLE.diameter / 2,
            links.FLUSH if flush else AXLE.length,
        ),
        DARK,
    )

    def ring(z, r, w):
        return pin(D, 0, z, r, w) - pin(D, 0, z - 1, 4, w + 2)

    for s in (-1, 1):
        add(
            f"bearing {s}",
            ring(P.rim_low if s < 0 else P.rim_high - AXLE.width, 11, 7),
            METAL,
        )
        add(
            f"shim {s}",
            ring(P.rim_low - AXLE.spacer if s < 0 else P.rim_high, 6, 2),
            DARK,
        )

    def tube(x, y):
        t = bench.spec.load().tube
        r = t.outer * 500
        shell = links.along(x, 0, r, L) - links.along(
            x - 1, 0, r - 1000 * t.wall, L + 2
        )
        return shell.translate((0, y, 0))

    add("upper", tube(P.seat, -P.offset), METAL)
    add("forearm", distal(tube(P.fore_seat, -d.fore_offset)), METAL)
    cord = cord_mesh(route(d, (fold - ZERO) / 360), d.cord)
    knots = [mesh(distal(d.anchor(s).knot().rotate((0, 0, -ZERO)))) for s in (-1, 1)]
    add("cord", trimesh.boolean.union([cord, *knots]), CORD)
    return sc
