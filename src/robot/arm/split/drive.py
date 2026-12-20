"""Opposed anchored roll strands and indexed elbow outlets."""

import math
from dataclasses import replace

import numpy as np

from robot.arm import catalog, router
from robot.arm.split.bank import X, Y, Z, form, rod
from robot.arm.turned import Section


def wheel(arm, name, origin, pitch, bore, width, normal):
    """Two independent annular grooves. Opposite ports at half-wrap in neutral."""
    s = arm.split
    outer = pitch + s.lip
    root = pitch - arm.tendon.line / 2
    half = arm.tripod.line_bore / 2
    if not (bore < root and half < s.lane < width / 2 - half):
        raise ValueError("roll cable channel breaks through wheel")
    profile = [(bore, -width / 2), (outer, -width / 2)]
    cuts = []
    for sign, n in zip((-1, 1), normal, strict=True):
        at = sign * s.lane
        profile.extend(
            [
                (outer, at - half),
                (root, at - half),
                (root, at + half),
                (outer, at + half),
            ]
        )
        # A radial eye opens into a larger axial pocket for the stopper.
        centre = origin + at * X
        anchor = centre - n * (bore + root) / 2
        cuts.append(router.cylinder("cut", anchor, X, n, half, -outer, 0))
        cuts.append(
            router.cylinder(
                "cut",
                anchor,
                n,
                X,
                half + s.lip,
                min(0, sign * width),
                max(0, sign * width),
            )
        )
    profile.extend([(outer, width / 2), (bore, width / 2)])
    return form(arm, name, [Section("new", origin, Y, X, tuple(profile)), *cuts])


def axes(arm, belt):
    g = arm.compact
    offset = Y * g.offset - Z * math.sqrt(belt.centres**2 - g.offset**2)
    unit = offset / belt.centres
    sine = (belt.large - belt.small) / belt.centres
    normals = tuple(
        sine * unit + sign * math.sqrt(1 - sine**2) * np.cross(X, unit)
        for sign in (-1, 1)
    )
    return offset, normals


def fixed(arm, belt):
    c = catalog.load().roll
    offset, normals = axes(arm, belt)
    origin = X * arm.compact.belt_x + Z * arm.split.height
    yield wheel(
        arm,
        "roll_winch",
        origin + offset,
        belt.small,
        c.pinion_bore / 2,
        c.pinion_face,
        normals,
    )
    for sign, n in zip((-1, 1), normals, strict=True):
        at = origin + X * arm.split.lane * sign
        yield rod(
            arm,
            f"roll_strand{sign}",
            at + belt.large * n,
            at + offset + belt.small * n,
            arm.tendon.line / 2,
            "urethane",
        )


def driven(arm, belt):
    _, outer, width = catalog.load().inner_drive.bush
    return wheel(
        arm,
        "roll_drum",
        X * arm.compact.belt_x,
        belt.large,
        outer / 2,
        width,
        axes(arm, belt)[1],
    )


def outlets(arm):
    # Angle from +X toward +Z, drum coordinates. Positive flex rotates
    # toward -Z. Upper strand pays out towards the lower outlet and vice versa.
    mid = sum(arm.split.range) / 2
    return mid - arm.split.stagger, mid + arm.split.stagger


def rotate(point, degrees):
    x, y = point
    a = math.radians(degrees)
    return (x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a))


def sector(sheet, degrees, window):
    """Reclock cable window and lightening holes, retain the drive bolt index."""
    angle = degrees + 90
    return replace(
        sheet,
        name="split_" + sheet.name,
        outline=tuple(rotate(p, angle) for p in sheet.outline),
        arc_centres=tuple(rotate(p, angle) if p else None for p in sheet.arc_centres),
        holes=tuple(
            replace(h, at=rotate(h.at, 180)) if h.diameter == window else h
            for h in sheet.holes
        ),
    )
