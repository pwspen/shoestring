"""Grooved textile eyes and swivelling metal stopper beads. Dimensions in metres."""

import math

import numpy as np

from robot.arm import catalog
from robot.arm.sheet import Sheet
from robot.arm.spec import SpecError
from robot.arm.turned import Form, Section

X, Y, Z = np.eye(3)


def keyhole(t, point):
    """Closed radial slot with a circular bearing seat at the outer end."""
    rise(t)
    radial = np.array(point) / t.radius
    tangent = np.array([-radial[1], radial[0]])
    h = t.line_bore / 2
    small = t.key_seat / 2
    b = math.sqrt(small**2 - h**2)
    inner = t.radius - t.key_offset

    def pt(x, y):
        return tuple(x * radial + y * tangent)

    return Sheet(
        "anchor_relief",
        "",
        0,
        0,
        outline=(
            pt(inner, h),
            pt(inner - h, 0),
            pt(inner, -h),
            pt(t.radius - b, -h),
            pt(t.radius + small, 0),
            pt(t.radius - b, h),
        ),
        arc_centres=(pt(inner, 0), pt(inner, 0), None, point, point, None),
    )


def direction(t, point):
    a = math.radians(t.flare)
    return math.cos(a) * X + math.sin(a) * np.array([0, *point]) / t.radius


def bell(arm, point):
    """Separate grooved eye captured by the two formed cheeks."""
    t = arm.tripod
    base = np.array(
        [
            arm.links["forearm"].length - t.guide,
            *(np.array(point) * t.guide_radius / t.radius),
        ]
    )
    stock = catalog.load().wrist
    outer = stock.eye_od / 2
    h = t.bell_depth
    rear = t.bell_inlet
    axis = direction(t, point)
    n = np.cross(X, np.array([0, *point]) / t.radius)
    r = t.bell_radius
    c = r + t.line_bore / 2
    # Turn the whole barrel with the throat. Both end faces are normal
    # to its axis, even on the more steeply inclined compact fan.
    if not 0 < min(h, rear) <= max(h, rear) < r:
        raise SpecError("invalid bellmouth rim depth")
    ends = [c - math.sqrt(r * r - d * d) for d in (rear, h)]
    if outer - max(ends) < t.clearance:
        raise SpecError("bellmouth rim too thin")
    bore = Section(
        "cut",
        base,
        n,
        axis,
        ((0, -rear), (ends[0], -rear), (ends[1], h), (0, h)),
        arcs=((1, (c, 0), -math.asin(rear / r) - math.asin(h / r)),),
    )
    waist, half = stock.groove_od / 2, stock.groove_width / 2
    if (
        not 0 < half < min(rear, h)
        or not c - math.sqrt(r * r - half * half) + t.clearance < waist < outer
    ):
        raise SpecError("eyelet groove needs bearing shoulders")
    outside = Section(
        "new",
        base,
        n,
        axis,
        (
            (0, -rear),
            (outer, -rear),
            (outer, -half),
            (waist, -half),
            (waist, half),
            (outer, half),
            (outer, h),
            (0, h),
        ),
    )
    return outside, bore


def diameter(t):
    stock = catalog.load().wrist
    return stock.wide_ball_od if t.wide else stock.ball_od


def rise(t):
    """Ball centre above the face of a sharp circular seat."""
    if not t.line_bore < t.key_seat < diameter(t):
        raise SpecError("ball must bridge the anchor slot")
    return math.sqrt(diameter(t) ** 2 - t.key_seat**2) / 2


def land(t):
    stock = catalog.load().wrist
    return math.sqrt(diameter(t) ** 2 - stock.ball_bore**2) / 2


def anchor(arm, i, point, axis):
    """A through-drilled ball can rock about its centre without moving the eye."""
    t = arm.tripod
    stock = catalog.load().wrist
    d, h = t.knot
    if not arm.tendon.line < stock.ball_bore < d < diameter(t):
        raise SpecError("stopper must bear on the drilled ball")
    centre = np.array([t.anchor + t.plate + rise(t), *point])
    radial = np.cross(axis, Y)
    radial /= np.linalg.norm(radial)
    a, b = land(t), stock.ball_bore / 2
    ball = Section(
        "new",
        centre,
        radial,
        axis,
        ((b, -a), (b, a)),
        arcs=((0, (0, 0), 2 * math.atan2(a, b)),),
    )
    yield Form(
        f"terminal{i}",
        "box",
        (diameter(t),) * 3,
        tuple(centre),
        "x",
        "aluminium",
        arm.materials["aluminium"].density,
        sections=(ball,),
    )
    knot = Section(
        "new", centre, radial, axis, ((0, a), (d / 2, a), (d / 2, a + h), (0, a + h))
    )
    yield Form(
        f"knot{i}",
        "box",
        (h, d, d),
        tuple(centre + axis * (a + h / 2)),
        "x",
        "urethane",
        arm.materials["urethane"].density,
        sections=(knot,),
    )
