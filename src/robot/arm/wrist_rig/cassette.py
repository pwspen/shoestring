"""One removable module, radial X, axle Y. Assembly positions in mm."""

from dataclasses import dataclass

import manifold3d as mf

from robot.arm import catalog
from robot.arm.bench_drive import box, pin
from robot.arm.wrist_rig.base import FLAT, MOUNTS, hexagon, nut, radial, radial_nut
from robot.arm.wrist_rig.route import FIXED, HOME, MID, PITCH, SEAT, SHOE, SPAN, STROKE

BEARING = catalog.load().bearings["625"]
OD = 1000 * BEARING.outer
WIDTH = 1000 * BEARING.width
AXLE = 500 * BEARING.bore
WHEELS = (MID - SPAN, MID + SPAN)
TIES = (32, 52, 76, 90)
INNER = 9.5
OUTER = INNER + 5
FORK = 4
MAGNET = SHOE + 6


@dataclass(frozen=True)
class Hall:
    # Trial carrier. The two M2.5 holes straddle the die along Z.
    pitch: float = 27
    width: float = 14
    disc: float = 5
    depth: float = 4
    trim: float = 4

    def check(self):
        if not (
            24 <= self.pitch <= 30 and 10 <= self.width <= 16 and 0 < self.trim <= 4
        ):
            raise ValueError("Hall carrier outside cheek land")
        if not (0 < self.disc <= 6 and 0 < self.depth <= 4):
            raise ValueError("Magnet too large for the shoe")


def axle(x, z, y, r, length):
    return pin(0, 0, y, r, length, 64).rotate((-90, 0, 0)).translate((x, 0, z))


def tie(z, y, radius, length):
    return axle(30.5, z, y, radius, length)


def saddle():
    part = box((SEAT + FLAT) / 2, 0, 28, SEAT - FLAT, 2 * INNER, 66)
    part -= radial(0, MID, FLAT - 1, 4.05, 12)
    for z in (28, 74):
        part += box(34, 0, z, 2, 2 * INNER, 28 if z == 28 else 20)
    for y, z in MOUNTS:
        part -= radial(y, z, FLAT - 1, 1.7, 14)
    for z in TIES:
        part -= tie(z, -10, 1.7, 20)
    return part


def cheek(hall, *, nuts=False):
    """Outer face up. Recess both screw ends inside a 60° sector."""

    def hole(x, z, radius):
        return axle(x, z, INNER - 1, radius, 7)

    hull = mf.Manifold.batch_hull
    part = hull(
        [box(30.5, INNER + 2.5, 28, 9, 5, 66)]
        + [axle(FIXED, z, INNER, 8, 5) for z in (*WHEELS, MID)]
    )
    for z in TIES:
        part -= tie(z, INNER - 1, 1.7, 7)
        if nuts:
            part -= hexagon(5.85, 11.1, 4).rotate((-90, 0, 0)).translate((30.5, 0, z))
        else:
            part -= tie(z, 11.3, 3.1, 4)
    for z in WHEELS:
        part -= hole(FIXED, z, 2.6)
        # Lightening ports either side of the centre rail.
        port_z = min(z, 88)
        part -= hull([hole(x, port_z, 4.5) for x in (43, 65)])
    part -= hull([hole(42, z, 6) for z in (MID - 10, MID + 10)])
    # Square ends stop the shoulder, with 0.3 mm nominal play above/below.
    part -= box(
        HOME - STROKE / 2,
        INNER + 2.5,
        MID - AXLE - 0.3,
        STROKE + 2 * AXLE,
        7,
        2 * AXLE + 0.6,
    )
    for z in (MID - hall.pitch / 2, MID + hall.pitch / 2):
        part -= hull([hole(MAGNET + dx, z, 1.4) for dx in (-hall.trim, hall.trim)])
    part -= hull([hole(x, MID, 4) for x in (MAGNET - STROKE, MAGNET)])
    return part


def slider(hall):
    """At the outer stop. A moving dowel runs in the fixed saddle bushing."""
    part = box(SHOE + 6, 0, MID - 8, 12, 17, 16)
    part -= radial(0, MID, SHOE - 1, 2.55, 11)
    for y in (-8.5, FORK):
        part += mf.Manifold.batch_hull(
            [box(SHOE + 9, y + 2.25, MID - 7, 4, 4.5, 14), axle(HOME, MID, y, 6, 4.5)]
        )
    part -= axle(
        MAGNET, MID, 8.5 - hall.depth - 0.1, hall.disc / 2 + 0.1, hall.depth + 1
    )
    return part - axle(HOME, MID, -10, 2.6, 20)


def rim():
    # Six mm wide. Flared 2 mm line groove at R10 with 0.03 relief.
    profile = [
        (OD / 2 + 0.04, 0),
        (12.5, 0),
        (12.5, 1),
        (10.5, 2),
        (PITCH - 1.03, 2.6),
        (PITCH - 1.03, 3.4),
        (10.5, 4),
        (12.5, 5),
        (12.5, 6),
        (OD / 2 + 0.04, 6),
    ]
    return mf.Manifold.revolve(mf.CrossSection(profile), quality=128)


def collar():
    return pin(0, 0, 0, 5, 6, 64) - pin(0, 0, -1, 2.85, 8, 64)


def carrier(hall):
    board = box(
        MAGNET, OUTER + 0.8, MID - hall.pitch / 2 - 3.5, hall.width, 1.6, hall.pitch + 7
    )
    for z in (MID - hall.pitch / 2, MID + hall.pitch / 2):
        board -= axle(MAGNET, z, OUTER - 1, 1.4, 4)
    return board


def wheel(x, z, gap):
    """625 and its inner-race spacers. The shoulder stops against a washer."""
    yield "rim", rim().rotate((-90, 0, 0)).translate((x, -3, z))
    yield "625", axle(x, z, -WIDTH / 2, OD / 2, WIDTH) - axle(x, z, -3, AXLE, 6)
    for i, y in enumerate((-gap, WIDTH / 2)):
        sleeve = axle(x, z, y, 4, gap - WIDTH / 2)
        yield f"shim {i}", sleeve - axle(x, z, y - 1, 2.55, gap + 1)
    bolt = axle(x, z, -15, AXLE, 30) + axle(x, z, -18.5, 4, 3.5)
    bolt += axle(x, z, 15, 2, 8)
    yield "shoulder", bolt
    yield "end washer", axle(x, z, 15, 4, 1) - axle(x, z, 14, 2.2, 3)
    yield "nut", axle(x, z, 16, 4.1, 3.2) - axle(x, z, 15, 2, 6)


def moving(hall):
    yield "slider", slider(hall)
    yield "magnet", axle(MAGNET, MID, 8.5 - hall.depth, hall.disc / 2, hall.depth)
    yield "pin", radial(0, MID, SHOE - 30, 2.5, 40)
    yield "nose collar", collar().rotate((0, 90, 0)).translate((SHOE - 6, 0, MID))
    yield from wheel(HOME, MID, FORK)


def fixed(hall):
    yield "front", cheek(hall, nuts=True)
    yield "back", cheek(hall).mirror((0, 1, 0))
    yield "saddle", saddle()
    yield "carrier", carrier(hall)
    yield "bushing", radial(0, MID, FLAT, 4, 10) - radial(0, MID, FLAT - 1, 2.5, 12)
    yield "heel collar", collar().rotate((0, 90, 0)).translate((SEAT, 0, MID))
    for z in WHEELS:
        for name, solid in wheel(FIXED, z, INNER):
            yield f"{z} {name}", solid
    for z in TIES:
        yield f"cross screw {z}", tie(z, -14.3, 2.75, 3) + tie(z, -11.3, 1.5, 25)
        yield (
            f"cross nut {z}",
            nut(5.5, 11.1, 2.4, 1.55).rotate((-90, 0, 0)).translate((30.5, 0, z)),
        )
    for y, z in MOUNTS:
        yield (
            f"saddle screw {y} {z}",
            radial(y, z, 15, 1.5, 20) + radial(y, z, 35, 2.75, 3),
        )
        yield f"saddle nut {y} {z}", radial_nut(y, z)
    for z in (MID - hall.pitch / 2, MID + hall.pitch / 2):
        yield (
            f"sensor screw {z}",
            axle(MAGNET, z, 7, 2.25, 2.5) + axle(MAGNET, z, INNER, 1.25, 10),
        )
        yield (
            f"sensor nut {z}",
            axle(MAGNET, z, OUTER + 1.6, 2.9, 2) - axle(MAGNET, z, 15, 1.25, 4),
        )
