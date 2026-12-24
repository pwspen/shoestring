"""Single-ended hanging STS3215 drive. The beam carries the entire winch."""

from functools import lru_cache
from math import atan2, degrees, hypot

import manifold3d as mf

from robot.arm import winch
from robot.arm.bench_drive import box, pin
from robot.arm.wrist_rig import base

Z = -28
Y = winch.RADIUS
# With 2 1/8 turns on the drum the upper tangent is under the sensing bore.
FRONT = base.EYE - winch.LOAD_Y
CAP = base.PLATE + winch.SPACER + winch.BAR
BOLTS = (-11, 11)
SWING = 0.125


def clamp_pose(solid):
    return base.turn(solid, base.CLOCK).translate((base.EYE, 0, 0))


def bridge(z, height):
    ends = [pin(x, 0, z, 5, height, 48) for x in BOLTS]
    return mf.Manifold.batch_hull(ends)


def strap():
    body = bridge(CAP, 4) - pin(0, 0, CAP - 1, 2.6, 6)
    for x in BOLTS:
        body -= pin(x, 0, CAP - 1, 1.7, 6)
    return clamp_pose(body)


def hanger():
    root = box(FRONT + 4, Y, -5, 16, 36, 13)
    body = mf.Manifold.batch_hull([clamp_pose(bridge(-5, 13)), root])
    for x in BOLTS:
        pocket = base.turn(base.slot(5.5, -2, 2.8, 15), 180 if x < 0 else 0)
        body -= clamp_pose((pin(0, 0, -6, 1.7, 15) + pocket).translate((x, 0, 0)))
    # A flared throat leads to the lined through bore in the cell.
    body -= pin(base.EYE, 0, -6, 2.5, 16)
    body -= mf.Manifold.cylinder(6, 4.5, 2.5, quality=64).translate((base.EYE, 0, -5))
    return body


def case_pose(solid):
    # Map the bench winch's local X to -Y, case depth to +X.
    return base.turn(solid, -90).translate((FRONT, Y, Z - winch.AXIS))


def cradle():
    # Same case clearances and rear keeper as the bench winch.
    x0 = FRONT + winch.FRONT
    back = FRONT + winch.SEAT_Y
    floor = Z - (winch.AXIS - winch.FLOOR) - 0.35
    mouth = Z + winch.CEILING - winch.AXIS
    shell = box((x0 + back) / 2, Y + 3, floor - 5, back - x0, 42, mouth - floor + 10)
    # Chamfer the two main corners of the transition to the hanger.
    shell += mf.Manifold.batch_hull(
        [
            box(FRONT + 4, Y, -6, 16, 36, 14),
            box((x0 + back) / 2, Y + 3, mouth, back - x0, 42, 4),
        ]
    )
    shell += hanger()
    shell -= box(FRONT + 21, Y, floor, 42, 2 * winch.HALF, mouth - floor)
    shell -= base.radial(Y, Z, x0 - 1, 12.5, 6)
    shell -= case_pose(winch.keeper_pin(winch.SEAT_Y, 10, winch.BACK + 2))
    shell -= case_pose(winch.keeper_pin(19, 2.25, 17))
    shell -= case_pose(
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
    yield "strap", strap()
    for x in BOLTS:
        head = CAP + 4
        screw = pin(x, 0, head, 2.75, 3) + pin(x, 0, head - 30, 1.5, 30)
        yield f"clamp screw {x}", clamp_pose(screw)
        yield (
            f"clamp nut {x}",
            clamp_pose(base.nut(5.5, -1.6, 2.4, 1.55).translate((x, 0, 0))),
        )
    yield "STS3215", case_pose(box(0, winch.BACK / 2, winch.FLOOR, *winch.CASE))
    for name, part in winch.keeper().items():
        yield name, case_pose(part)
    horn = pin(0, 0, -2.5, 9.975, 2.5)
    for angle in range(0, 360, 90):
        horn -= base.turn(pin(winch.PCD / 2, 0, -3, 1.5, 4, 48), angle)
        screw = pin(winch.PCD / 2, 0, winch.SEAT - 6, 1.5, 6, 48) + pin(
            winch.PCD / 2, 0, winch.SEAT, 2.75, 3, 48
        )
        yield f"horn screw {angle}", drum_pose(base.turn(screw, angle), winch.NEUTRAL)
    yield "horn", drum_pose(horn, winch.NEUTRAL)
    yield "lead", lead(winch.NEUTRAL)
    yield "drum", drum_pose(drum(), winch.NEUTRAL)


def tangent(turns):
    """Point on the live wrap. The lead traverses the helical pitch along X."""
    return FRONT + winch.HORN_FACE - winch.path(turns)[1], 0, Z


def lead(turns):
    """Straight 2 mm line between live wrap and entrance to cell."""
    x, _, z = tangent(turns)
    dx = base.EYE - x
    dz = 8 - z
    return (
        pin(0, 0, 0, 1, hypot(dx, dz), 32)
        .rotate((0, degrees(atan2(dx, dz)), 0))
        .translate((x, 0, z))
    )
