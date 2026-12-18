"""Mirror-bent aluminum blanks capture a grooved guide and the idler pin."""

import math

import numpy as np

from robot.arm import catalog
from robot.arm.sheet import Hole, Sheet
from robot.arm.spec import SpecError
from robot.arm.turned import Form, Section

X = np.array([1.0, 0, 0])


def pattern(arm):
    """Coordinates along the tube and radially outward, from the tube lip."""
    t = arm.tripod
    eye = catalog.load().wrist
    gap = t.pulley_width / 2 + 2 * t.running
    bend = t.foot_bend + t.pulley_wall
    x0 = t.flange + bend

    # The walls meet the two sides of the eye at chords, not diameters.
    def chord(d):
        if d / 2 <= gap:
            raise SpecError("cheeks miss the eyelet groove")
        return math.sqrt((d / 2) ** 2 - gap**2) + t.running

    seat, lip = chord(eye.groove_od), chord(eye.eye_od)
    nose = eye.groove_width / 2 - t.running
    if nose <= 0 or seat >= lip - t.clearance:
        raise SpecError("eyelet cannot be captured")
    angle = math.radians(t.flare)

    def tip(u, v):
        return (
            t.fan + u * math.cos(angle) - v * math.sin(angle),
            t.guide_radius + u * math.sin(angle) + v * math.cos(angle),
        )

    back = -t.bell_inlet - t.running
    edge = lip + t.pin_land
    axle = arm.bank.exit_radius + t.cord_bend
    low = axle - t.pin_land
    high = t.brace_radius + t.brace_pad
    path = (
        (x0, low),
        (t.pulley_offset + t.pin_land, low),
        tip(nose, -edge),
        tip(nose, -seat),
        tip(-nose, -seat),
        tip(-nose, -lip),
        tip(back, -lip),
        tip(back, lip),
        tip(-nose, lip),
        tip(-nose, seat),
        tip(nose, seat),
        tip(nose, edge),
        (t.pulley_offset, high),
        (x0, high),
    )
    return path, Hole((t.pulley_offset, axle), t.pulley_pin), gap


def flat(arm):
    t = arm.tripod
    path, pin, gap = pattern(arm)
    x0, low = path[0]
    high = path[-1][1]
    arc = math.pi / 2 * (t.foot_bend + t.neutral_factor * t.pulley_wall)
    fold = x0 - arc / 2
    reach = t.brace_pitch / 2 - gap - t.foot_bend - t.pulley_wall
    if reach <= catalog.load().bolts["m3"].head[0] / 2:
        raise SpecError("idler screw fouls bend")
    screw = x0 - arc - reach
    foot = screw - t.brace_pad
    return Sheet(
        "idler_cheek",
        "",
        t.pulley_wall,
        arm.materials["aluminium"].density,
        outline=((foot, low), *path[1:-1], (foot, high)),
        holes=(
            pin,
            Hole((screw, t.brace_radius), catalog.load().bolts["m3"].clearance),
        ),
        bends=(((fold, low), (fold, high)),),
    )


def cheek(arm, base, i, side, r, n, hole):
    t = arm.tripod
    path, pin, gap = pattern(arm)
    x0, low = path[0]
    high = path[-1][1]
    wall = t.pulley_wall
    outer = wall + t.foot_bend
    y0 = gap + outer
    edge = t.brace_pitch / 2 + t.brace_pad
    y = gap if side > 0 else -gap - wall
    # The folded cross section includes both tangent radii. Extrude from
    # the upper edge on one hand and from the lower edge on the other.
    mid = (x0, y0)
    bend = Section(
        "join",
        base + (high if side > 0 else low) * r,
        X,
        side * n,
        (
            (x0, gap),
            (t.flange, y0),
            (t.flange, edge),
            (t.flange + wall, edge),
            (t.flange + wall, y0),
            (x0, gap + wall),
        ),
        high - low,
        arcs=((0, mid, -math.pi / 2), (4, mid, math.pi / 2)),
    )

    def drill(origin, u, v, d):
        return Section(
            "cut", origin, u, v, ((0, 0), (d / 2, 0), (d / 2, wall), (0, wall))
        )

    sections = (
        Section("new", base + y * n, X, r, path, wall),
        bend,
        drill(base + y * n + pin.at[0] * X + pin.at[1] * r, X, n, pin.diameter),
        drill(base + t.flange * X + [0, *hole.at], r, X, hole.diameter),
    )
    # Use the folded bounds for the same box-inertia estimate as other profiles.
    corners = [base + x * X + z * r + u * n for x, z in path for u in (y, y + wall)]
    corners.extend(base + t.flange * X + side * edge * n + z * r for z in (low, high))
    lo, hi = np.min(corners, axis=0), np.max(corners, axis=0)
    return Form(
        f"wrist_cheek{i}_{side}",
        "box",
        tuple(hi - lo),
        tuple((hi + lo) / 2),
        "x",
        "aluminium",
        arm.materials["aluminium"].density,
        sections=sections,
    )
