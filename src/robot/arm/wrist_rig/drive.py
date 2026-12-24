"""Tangential STS3215 sleeve on top of the sensing end. Dimensions in mm."""

from functools import lru_cache
from math import atan2, degrees, hypot

import manifold3d as mf

from robot.arm import winch
from robot.arm.bench_drive import box, pin
from robot.arm.wrist_rig import base, route

Z = 49
Y = winch.RADIUS
# At 2 1/8 turns the vertical tangent passes through the outer screw axis.
FRONT = base.EYE - winch.LOAD_Y
SEAT = base.PLATE + winch.SPACER + winch.BAR
PAD = 6
SWING = 0.125


def case_pose(solid):
    # Bench X becomes height, Y points radially outward, Z runs along the tangent.
    return solid.transform(((0, 1, 0, FRONT), (0, 0, 1, Y - winch.AXIS), (1, 0, 0, Z)))


def keeper_pose(solid):
    return case_pose(solid.mirror((1, 0, 0)))


def cradle():
    x0 = FRONT + winch.FRONT
    back = FRONT + winch.SEAT_Y
    lo = Y - (winch.AXIS - winch.FLOOR) - 0.35
    hi = Y + winch.CEILING - winch.AXIS
    bottom = SEAT - 3
    mid = (lo + hi) / 2
    # Both pairs use the same local beam frame. Keep the live tangent on
    # the outer bolt, extending the seat back toward the second thread.
    center = sum(base.FREE_PAIR) / 2
    length = winch.SPACING + 2 * winch.OFFSET
    pad = base.at_pair(box(base.TANGENT, center, bottom, 20, length, 3 + PAD))
    root = box(x0 + 5, mid, bottom, 10, hi - lo + 10, 3 + PAD)
    pad = mf.Manifold.batch_hull([pad, root])
    channel = box(base.TANGENT, center, bottom - 1, winch.BAR + 0.5, length + 2, 4)
    pad -= base.at_pair(channel)
    for y in base.FREE_PAIR:
        pad -= base.at_pair(pin(base.TANGENT, y, bottom - 1, 2.25, 14))
    # Rounded crown. The case slides in from the outer end of the sleeve.
    top = Z + 18.5
    outer = mf.Manifold.batch_hull(
        [
            box((x0 + back) / 2, mid, bottom, back - x0, hi - lo + 10, 5),
            *[base.radial(y, top - 5, x0, 5, back - x0) for y in (lo, hi)],
        ]
    )
    # Slope the underside into a 5 mm floor underneath the case.
    floor = Z - winch.HALF - 5
    relief = mf.CrossSection(
        [
            (x0 + 10, bottom),
            (x0 + 10 + floor - bottom, floor),
            (back + 1, floor),
            (back + 1, bottom - 1),
            (x0 + 10, bottom - 1),
        ][::-1]
    )
    outer -= relief.extrude(70).rotate((90, 0, 0)).translate((0, 40, 0))
    # Keep the high keeper boss behind the lower spring pulley.
    outer += box(FRONT + 24, Y + winch.KEEPER_Z - winch.AXIS, top - 3, 15, 14, 8.5)
    shell = pad + outer
    shell -= box(FRONT + 21, mid, Z - winch.HALF, 42, hi - lo, 2 * winch.HALF)
    shell -= base.radial(Y, Z, x0 - 1, 12.5, 6)
    shell -= keeper_pose(winch.keeper_pin(winch.SEAT_Y, 10, winch.BACK + 2))
    shell -= keeper_pose(winch.keeper_pin(19, 2.25, 17))
    shell -= keeper_pose(
        box(
            winch.KEEPER_X + 4.2 - 8,
            winch.NUT_Y + 1.4,
            winch.KEEPER_Z - 3.65,
            16,
            3.6,
            7.3,
        )
    )
    return shell


def drum_pose(body, turns):
    phase, _ = winch.path(turns)
    return base.turn(body, -degrees(phase)).transform(
        ((0, 0, -1, FRONT + winch.HORN_FACE), (-1, 0, 0, Y), (0, 1, 0, Z))
    )


@lru_cache(maxsize=1)
def drum():
    return winch.drum()


def hardware():
    yield "cradle", cradle()
    head = SEAT + PAD
    for i, y in enumerate(base.FREE_PAIR):
        screw = pin(base.TANGENT, y, head - 10, 2, 10, 48) + pin(
            base.TANGENT, y, head, 3.8, 2.2, 48
        )
        yield f"cell screw {i}", base.at_pair(screw)
    yield "STS3215", case_pose(box(0, winch.BACK / 2, winch.FLOOR, *winch.CASE))
    for name, part in winch.keeper().items():
        yield name, keeper_pose(part)
    horn = pin(0, 0, -2.5, 9.975, 2.5)
    for angle in range(0, 360, 90):
        horn -= base.turn(pin(winch.PCD / 2, 0, -3, 1.5, 4, 48), angle)
        screw = pin(winch.PCD / 2, 0, winch.SEAT - 6, 1.5, 6, 48) + pin(
            winch.PCD / 2, 0, winch.SEAT, 2.75, 3, 48
        )
        yield f"horn screw {angle}", drum_pose(base.turn(screw, angle), winch.NEUTRAL)
    yield "horn", drum_pose(horn, winch.NEUTRAL)
    yield "drum", drum_pose(drum(), winch.NEUTRAL)


def tangent(turns):
    """Point on the live wrap. The lead traverses the helical pitch along X."""
    return FRONT + winch.HORN_FACE - winch.path(turns)[1], 0, Z


def lead(turns, drop=0):
    """Live segment ending at the vertical tangent of the bottom guide."""
    x, _, z = tangent(turns)
    z -= drop
    dx = base.EYE - x
    dz = route.MID - route.SPAN + base.LIFT - z
    return (
        pin(0, 0, 0, 1, hypot(dx, dz), 32)
        .rotate((0, degrees(atan2(dx, dz)), 0))
        .translate((x, 0, z))
    )
