"""Three tangential beams. Station zero pulls along +Z through (EYE, 0)."""

from math import atan2, cos, degrees, hypot, pi, sin, sqrt

import manifold3d as mf

from robot.arm.bench_drive import box, pin
from robot.arm.winch import BAR, CELL_LENGTH, OFFSET, SPACER, SPACING

STATIONS = (0, 120, 240)
TANGENT = 32.2
PAIR = (-SPACING / 2, SPACING / 2)
ARM = CELL_LENGTH - 2 * OFFSET - SPACING / 2
EYE = hypot(TANGENT, ARM)
CLOCK = -degrees(atan2(ARM, TANGENT))
PLATE = 5
BACK = 6
ALL = tuple(range(0, 360, 60))
TIE_R = 20
DROP = 40
HUB = 10
# The spring geometry stays in its original local frame.
LIFT = 45
FOOT = 8
FLAT = 23
MOUNTS = [(y, z) for y in (-5, 5) for z in (41, 84)]


def radial(y, z, start, r, length):
    return pin(0, 0, start, r, length, 48).rotate((0, 90, 0)).translate((0, y, z))


def turn(solid, angle):
    return solid.rotate((0, 0, angle))


def at_pair(solid):
    return turn(solid, CLOCK)


def bolt_pattern(radius, z, depth):
    return at_pair(union([pin(TANGENT, y, z, radius, depth, 48) for y in PAIR]))


def union(solids):
    return mf.Manifold.batch_boolean(solids, mf.OpType.Add)


def hexagon(af, z, height):
    """Hexagon with flats parallel to X."""
    return pin(0, 0, z, af / sqrt(3), height, 6)


def nut(af, z, height, r):
    return hexagon(af, z, height) - pin(0, 0, z - 1, r, height + 2, 32)


def slot(af, z, height, reach):
    return hexagon(af + 0.35, z, height) + box(
        reach / 2, 0, z, reach, af + 0.35, height
    )


def radial_nut(y, z, *, tool=False):
    if tool:
        shape = hexagon(5.85, 10, 9.5)
    else:
        shape = nut(5.5, 17.1, 2.4, 1.55)
    return shape.rotate((0, 90, 0)).translate((0, y, z))


def rod_holes(part):
    for angle in STATIONS:
        part -= turn(pin(TIE_R, 0, -160, 2.25, 161, 48), angle)
    return part


def raise_module(solid):
    return solid.translate((0, 0, LIFT))


def tower():
    body = pin(0, 0, 0, 37.5, PLATE, 192) + pin(0, 0, PLATE, 25, 100 + LIFT, 192)
    # R2.5 root below the beam underside. Clear the fixed-end spacers.
    arc = [
        (27.5 - 2.5 * sin(i * pi / 32), PLATE + 2.5 - 2.5 * cos(i * pi / 32))
        for i in range(17)
    ]
    root = mf.CrossSection([(24, PLATE), *arc, (24, PLATE + 2.5)])
    body += mf.Manifold.revolve(root, quality=192)
    body -= pin(0, 0, -1, 15, 107 + LIFT, 144)
    for angle in STATIONS:
        body -= turn(bolt_pattern(2.25, -1, 7), angle)
        ties = pin(TIE_R, 0, -1, 2.25, 14, 48)
        ties += slot(7, 5.6, 3.6, 10).translate((TIE_R, 0, 0))
        body -= turn(ties, angle)
    # All six saddles share the same flats and inward-facing nut traps.
    cuts = box(FLAT + 5, 0, 26, 10, 30, 69)
    cuts += radial(0, 65, 13, 3.6, 13)
    for y, z in MOUNTS:
        cuts += radial(y, z, 13, 1.7, 12) + radial_nut(y, z, tool=True)
    wrist = pin(20, 0, 95.5, 1.7, 11, 48) + slot(5.5, 98.3, 2.8, 9).translate(
        (20, 0, 0)
    )
    for angle in ALL:
        body -= turn(raise_module(cuts), angle)
        body -= turn(raise_module(wrist), angle + 30)
    return body


def backer():
    # Continuous inner hoop, mounting spokes and full-depth washer lands.
    body = pin(0, 0, -BACK, 25, BACK, 144)
    spokes = at_pair(box(27, 0, -BACK, 22, 21, BACK))
    for angle in STATIONS:
        body += turn(spokes, angle)
    body ^= pin(0, 0, -BACK, 37.5, BACK, 192)
    body -= pin(0, 0, -7, 15, 8)
    for angle in STATIONS:
        body -= turn(bolt_pattern(2.25, -7, 8), angle)
    return rod_holes(body)


def cell():
    z = PLATE + SPACER
    bar = box(TANGENT, (ARM + PAIR[0]) / 2, z, BAR, CELL_LENGTH, BAR)
    for y in (*PAIR, ARM):
        bar -= pin(TANGENT, y, z - 1, 2, BAR + 2, 48)
    return at_pair(bar)


def load_stack():
    """One cell, the two stand-offs and the screw stack under each."""
    yield "beam", cell()
    for i, y in enumerate(PAIR):
        spacer = pin(TANGENT, y, PLATE, 4, SPACER, 48)
        washer = pin(TANGENT, y, -BACK - 1, 4, 1, 48)
        bore = pin(TANGENT, y, -8, 2.2, 18, 48)
        yield f"spacer {i}", at_pair(spacer - bore)
        yield f"washer {i}", at_pair(washer - bore)
        screw = pin(TANGENT, y, -BACK - 5, 3.5, 4, 48)
        screw += pin(TANGENT, y, -BACK - 1, 2, 20, 48)
        yield f"M4x20 {i}", at_pair(screw)


def spacer_tube(z, h):
    return rod_holes(pin(0, 0, z, 25, h, 144) - pin(0, 0, z - 1, 15, h + 2))


def foot():
    height = FOOT + 6
    z = -BACK - HUB - height
    pad = pin(0, 0, z, 32, height)
    for angle in STATIONS:
        toe = pin(73, 0, z, 10, height)
        toe = (toe + pin(16, 0, z, 17, height)).hull() - pin(
            73, 0, z - 1, 2.8, height + 2
        )
        # Insert a plain M5 nut from the toe for mounting from below the bench.
        toe -= slot(8, z + 6, 4.5, 15).translate((73, 0, 0))
        pad += turn(toe, angle)
    for angle in STATIONS:
        pad -= turn(pin(TIE_R, 0, z - 1, 5.25, 7), angle)
    pad += pin(0, 0, -BACK - HUB, 25, HUB, 144)
    return rod_holes(pad - pin(0, 0, z - 1, 12, height + HUB + 2))


def extension():
    top = PLATE - DROP
    plate = pin(0, 0, top - 11, 37.5, 11, 192) - pin(0, 0, top - 12, 15, 13)
    for angle in STATIONS:
        plate -= turn(bolt_pattern(2.25, top - 12, 13), angle + 60)
    return {
        "second plate": rod_holes(plate),
        "spacer tube": spacer_tube(top, -BACK - top),
    }


def pedestal(extra):
    """The same stand and foot fit either stack, with longer ties for six."""
    shift = DROP if extra else 0
    z = -BACK - HUB - shift
    yield "foot", foot().translate((0, 0, -shift))
    bottom = z - FOOT - 1
    for angle in STATIONS:
        screw = pin(TIE_R, 0, bottom, 2, 35 + shift) + pin(TIE_R, 0, bottom - 4, 3.5, 4)
        washer = pin(TIE_R, 0, bottom, 4.5, 1) - pin(TIE_R, 0, bottom - 1, 2.2, 3)
        yield (
            f"bench nut {angle}",
            turn(nut(8, z - 8, 4, 2.6).translate((73, 0, 0)), angle),
        )
        yield f"tie {angle}", turn(screw, angle)
        yield f"tie washer {angle}", turn(washer, angle)
        yield (
            f"anchor {angle}",
            turn(nut(7, 5.6, 3.2, 2.1).translate((TIE_R, 0, 0)), angle),
        )
    for angle in ALL:
        yield (
            f"wrist nut {angle}",
            turn(nut(5.5, 98.3 + LIFT, 2.4, 1.55).translate((20, 0, 0)), angle + 30),
        )
