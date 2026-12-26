"""Inspection solids in metres. Local digit coordinates follow model.Study.frames."""

from math import cos, pi

import numpy as np
from manifold3d import CrossSection
from manifold3d import Manifold as M

from robot.arm import tool
from robot.arm.paddle.model import Frame, X, Y, Z, turn


def box(centre, size):
    return M.cube(size, center=True).translate(centre)


def pin(centre, radius, width):
    return M.cylinder(width, radius, quality=64, center=True).translate(centre)


def strip(points, width):
    return CrossSection([points]).extrude(width).translate(-Z * width / 2)


def arc(radius, angles, thickness):
    radial = np.column_stack((np.cos(angles), np.sin(angles)))
    return np.vstack(
        ((radius + thickness / 2) * radial, (radius - thickness / 2) * radial[::-1])
    )


def web(size, angle, lateral=False):
    length, depth, width = size
    if lateral:
        depth, width = width, depth
    if abs(angle) < 1e-8:
        solid = box(X * length / 2, (length, depth, width))
    else:
        r = length / angle
        solid = strip(
            arc(r, np.linspace(pi / 2, pi / 2 - angle, 25), depth)[::-1] - [0, r], width
        )
    return solid.rotate((-90, 0, 0)) if lateral else solid


def pad(s, pair):
    p, f = s.p, s.f
    r = f.radius
    # Extend both medial cheeks to the seam. Leave the transverse void open.
    mid = (r - f.lane) / 2 if pair else 0
    width = 2 * (r - mid) if pair else p.flex[2]

    def capsule(radius):
        return M.batch_hull(
            [
                pin((u - p.flex[0] / 2, 0, mid), radius, width)
                for u in (p.pad_start, f.distal)
            ]
        )

    return capsule(r) - capsule(r - p.skin)


def shoulder(s):
    p, f = s.p, s.f
    width = p.flex[2]
    length = s.start - s.split_end
    bulb = pin(X * (p.shoulder - s.split_end), f.knuckle, width)
    if s.start > p.shoulder:
        bulb += box(
            X * ((p.shoulder + s.start) / 2 - s.split_end),
            (s.start - p.shoulder, 2 * f.knuckle, width),
        )
    return bulb ^ box(X * length / 2, (length, 2 * f.knuckle, width))


def digit(s, pose, lane, bulb, cap):
    """Parts for one branch, before uniting it with the common heel."""
    base, mid, tip = s.frames(pose, lane)
    p = s.p
    if lane:
        neck = web(p.lateral, pose.spread, True)
    else:
        neck = box(X * p.lateral[0] / 2, (*p.lateral[:2], p.flex[2]))
    yield base.place(neck.translate(X * p.heel))
    yield mid.place(bulb)
    bend = pose.other if lane < 0 and pose.other is not None else pose.bend
    yield mid.place(web(p.flex, bend).translate(X * (s.start - s.split_end)))
    reach = p.pad_start - p.flex[0] / 2 - s.f.radius + p.skin / 2
    yield tip.place(box(X * reach / 2, (reach, p.flex[1], p.flex[2])))
    yield tip.place(cap)


def palm(s):
    p = s.p
    x, y, z = p.cup
    r = (y * y + p.rise**2) / (2 * p.rise)
    a = np.arcsin(y / r)

    # Tangent rolled lips lead into unsupported side walls. Both rails
    # are behind the catching surface so the walls can buckle under impact.
    def half(offset):
        angles = np.linspace(0, a, 33)
        tray = [x + r, 0] + (r - offset) * np.column_stack(
            (-np.cos(angles), np.sin(angles))
        )
        angles = np.linspace(-a, pi / 2, 33)
        centre = (x + p.rise - p.roll * cos(a), s.anchor_y - p.roll)
        lip = centre + (p.roll + offset) * np.column_stack(
            (np.cos(angles), np.sin(angles))
        )
        return np.vstack([tray, lip[1:], [p.seat, s.anchor_y + offset]])

    def profile(offset):
        top = half(offset)
        return np.vstack([top[:0:-1] * [1, -1], top])

    t = p.membrane / 2
    return strip(np.vstack([profile(t), profile(-t)[::-1]]), 2 * z)


def frame(s):
    p, f = s.p, s.f
    plate = f.plate
    end = s.face + plate
    span = s.rail_z + p.rail / 2
    back = box(
        (s.face + plate / 2, 0, 0),
        (plate, 2 * (f.offset + p.drum + p.return_band[0]), 2 * span),
    )
    for hole in tool.pattern(s.arm.tripod):
        bore = pin((0, 0, 0), hole.diameter / 2, plate * 2).rotate((0, 90, 0))
        back -= bore.translate((s.face + plate / 2, *hole.at))
    support, y = p.seat, s.anchor_y
    for side in (-1, 1):
        axis = np.array([s.pin, side * f.offset, 0])
        back += pin((support, side * y, 0), p.rail / 2, 2 * s.rail_z)
        for sign in (-1, 1):
            z = s.rail_z * sign
            rail = M.batch_hull(
                [pin((u, side * f.offset, z), p.drum, p.rail) for u in (end, s.pin)]
            )
            rail += box(
                (support, side * (y + f.offset) / 2, z),
                (p.rail, f.offset - y + p.rail, p.rail),
            )
            back += rail - pin(
                axis + z * Z, f.pin / 2 + s.arm.tripod.running, 2 * p.rail
            )
    return back - palm(s)


def axle(s, pair):
    return pin(
        (s.pin, (-1 if pair else 1) * s.f.offset, 0),
        s.f.pin / 2,
        2 * s.rail_z + s.p.rail,
    )


def pivot(s, pair):
    f, p = s.f, s.p
    width = 2 * (f.radius + pair * f.lane)
    return (
        pin(np.zeros(3), p.drum, width)
        - pin(np.zeros(3), f.pin / 2 + s.arm.tripod.running, width)
    ).translate((s.pin, (-1 if pair else 1) * f.offset, 0))


def heel(s, pose, pair, *, returns=True):
    """Common saddle and integral dorsal return wrapping onto the moving drum."""
    f, p = s.f, s.p
    width = 2 * (f.radius + pair * f.lane)
    mount = box(X * p.heel / 2, (p.heel, p.lateral[1], width)) - pin(
        np.zeros(3), p.drum, width
    )
    local = Frame(np.zeros(3), turn(pose.opening)).place(mount)
    if returns:
        local += strap(s, pose.opening, pair)
    local = local.translate((s.pin, f.offset, 0))
    return local.mirror(Y) if pair else local


def strap(s, opening, pair, *, trim=False):
    f, p = s.f, s.p
    t, w = p.return_band
    length = s.pin - s.face - f.plate
    r = p.drum + t / 2
    tail = box((-length / 2, r, 0), (length, t, w))
    band = strip(arc(r, np.linspace(pi / 2, opening, 40), t)[::-1], w)
    if trim:
        # Separate the wrap at the saddle face for a rigid two-body model.
        band = band.trim_by_plane(turn(opening) @ Y, p.lateral[1] / 2)
        if opening > 0:
            tail = tail.trim_by_plane(turn(opening) @ Y, p.lateral[1] / 2)
    strap = tail + band
    if pair:
        strap = strap.translate(f.lane * Z) + strap.translate(-f.lane * Z)
    return strap
