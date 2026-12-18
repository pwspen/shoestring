"""Rounded wrist exits and removable stopper cups. Dimensions in metres."""

import math

import numpy as np

from robot.arm.sheet import Sheet
from robot.arm.solid import Solid, with_mass
from robot.arm.spec import SpecError
from robot.arm.turned import Form, Section

X, Y, Z = np.eye(3)


def keyhole(t, point):
    """Two round lobes joined by a line-width throat. Cut as one contour."""
    radial = np.array(point) / t.radius
    tangent = np.array([-radial[1], radial[0]])
    h = t.line_bore / 2
    big, small = t.key_load / 2, t.key_seat / 2
    a, b = math.sqrt(big**2 - h**2), math.sqrt(small**2 - h**2)
    inner = t.radius - t.key_offset

    def pt(x, y):
        return tuple(x * radial + y * tangent)

    outline = (
        pt(inner + a, h),
        pt(inner - big, 0),
        pt(inner + a, -h),
        pt(t.radius - b, -h),
        pt(t.radius + small, 0),
        pt(t.radius - b, h),
    )
    return Sheet(
        "keyhole",
        "",
        0,
        0,
        outline=outline,
        arc_centres=(pt(inner, 0), pt(inner, 0), None, point, point, None),
    )


def keyed_seat(t, point):
    # D flat on the tangential side locks the outward clocking of the bore.
    radial = np.asarray(point) / t.radius
    normal = np.cross(X, [0, *radial])[1:]
    radius = t.eye / 2
    flat = radius - t.keeper / 2
    chord = math.sqrt(radius**2 - flat**2)
    p = np.asarray(point)
    return Sheet(
        "keyed_seat",
        "",
        0,
        0,
        outline=(
            tuple(p + normal * flat - radial * chord),
            tuple(p + normal * flat + radial * chord),
            tuple(p - normal * radius),
        ),
        arc_centres=(None, point, point),
    )


def direction(t, point):
    a = math.radians(t.flare)
    return math.cos(a) * X + math.sin(a) * np.array([0, *point]) / t.radius


def keeper(arm, name, origin, r):
    """Elastomer retaining ring in a shallow external groove."""
    w = arm.tripod.keeper
    section = Section(
        "new", origin, Y, X, ((r, -w / 2), (r + w, -w / 2), (r + w, w / 2), (r, w / 2))
    )
    return Form(
        name,
        "box",
        (w, 2 * (r + w), 2 * (r + w)),
        tuple(origin),
        "x",
        "urethane",
        arm.materials["urethane"].density,
        sections=(section,),
    )


def trumpet(arm, i, point):
    t = arm.tripod
    base = np.array([arm.links["forearm"].length - t.guide, *point])
    outer, seat = t.bell_od / 2, t.eye / 2 - t.running
    root = seat - t.keeper / 2
    h = t.bell_depth
    rear = t.bell_inlet
    operation = Section(
        "new",
        base,
        Y,
        X,
        (
            (0, -rear),
            (seat, -rear),
            (seat, -t.plate - t.keeper),
            (root, -t.plate - t.keeper),
            (root, -t.plate),
            (seat, -t.plate),
            (seat, 0),
            (outer, 0),
            (outer, h),
            (0, h),
        ),
    )
    axis = direction(t, point)
    n = np.cross(X, np.array([0, *point]) / t.radius)
    r = t.bell_radius
    c = r + t.line_bore / 2
    # Extend the bore cutter beyond both faces even where the axis is inclined.
    reach = h * axis[0] + outer * math.sin(math.radians(t.flare)) + t.running
    if not h < reach < r:
        raise SpecError("invalid bellmouth depth")
    # At each end the thinnest rim lies in the plane of the tilt.
    # On the back use the inscribed radius of the keyed barrel as a bound.
    for depth, available in ((h, outer), (rear, root)):
        offset = depth + c * math.sin(math.radians(t.flare))
        if (
            offset >= r
            or available - (c * axis[0] - math.sqrt(r * r - offset * offset))
            < t.clearance
        ):
            raise SpecError("bellmouth rim too thin for inclined bore")
    edge = c - math.sqrt(r * r - reach * reach)
    bore = Section(
        "cut",
        base,
        n,
        axis,
        ((0, -reach), (edge, -reach), (edge, reach), (0, reach)),
        arcs=((1, (c, 0), -2 * math.asin(reach / r)),),
    )
    # The keeper groove runs up to the flat. Leave the flange intact.
    flat = Section(
        "cut",
        base - X * (rear + t.running),
        n,
        np.cross(X, n),
        ((root, -outer), (outer, -outer), (outer, outer), (root, outer)),
        rear + t.running,
    )
    part = Form(
        f"wrist_exit{i}",
        "box",
        (rear + h, 2 * outer, 2 * outer),
        tuple(base + X * (h - rear) / 2),
        "x",
        "petg",
        arm.materials["petg"].density,
        printed=True,
        sections=(operation, bore, flat),
    )
    wire = math.hypot(t.fan, t.radius - arm.bank.exit_radius) + t.guide + t.anchor
    yield with_mass(part, part.mass + t.wire_density * wire)
    yield keeper(arm, f"wrist_clip{i}", base - X * (t.plate + t.keeper / 2), root)


def anchor(arm, i, point):
    t = arm.tripod
    base = np.array([t.anchor, *point])
    d, h = t.knot
    if (
        not t.line_bore < d < t.cup_bore < t.cup_od < t.key_load
        or t.key_seat >= t.cup_od
    ):
        raise SpecError("stopper must seat in cup and pass loading hole")
    seat = t.key_seat / 2 - t.running
    root = seat - t.keeper / 2
    back = t.plate + t.cup_lip
    front = back + t.cup_depth
    depth = t.cup_entry
    r = t.bell_radius
    c = r + t.line_bore / 2
    edge = c - math.sqrt(r * r - depth**2)
    section = Section(
        "new",
        base,
        Y,
        X,
        (
            (edge, -depth),
            (seat, -depth),
            (seat, -t.keeper),
            (root, -t.keeper),
            (root, 0),
            (seat, 0),
            (seat, t.plate),
            (t.cup_od / 2, t.plate),
            (t.cup_od / 2, front),
            (t.cup_bore / 2, front),
            (t.cup_bore / 2, back),
            (t.line_bore / 2, back),
            (t.line_bore / 2, 0),
        ),
        arcs=((12, (c, 0), math.asin(depth / r)),),
    )
    yield Form(
        f"terminal{i}",
        "box",
        (front + depth, t.cup_od, t.cup_od),
        tuple(base + X * (front - depth) / 2),
        "x",
        "petg",
        arm.materials["petg"].density,
        printed=True,
        sections=(section,),
    )
    yield keeper(arm, f"keeper{i}", base - X * t.keeper / 2, root)
    yield Solid(
        f"knot{i}",
        "cylinder",
        (d / 2, h, 0),
        tuple(base + X * (back + h / 2)),
        "x",
        "urethane",
        arm.materials["urethane"].density,
    )
