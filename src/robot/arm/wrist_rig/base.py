"""Three tangential beams. Station zero pulls along +Z through (EYE, 0)."""

from math import atan2, cos, degrees, hypot, pi, sin, sqrt

import manifold3d as mf

from robot.arm.bench_drive import box, pin
from robot.arm.winch import BAR, CELL_LENGTH, OFFSET, SPACER, SPACING

STATIONS = (0, 120, 240)
TANGENT = 32.2
PAIR = (-SPACING / 2, SPACING / 2)
ARM = CELL_LENGTH - 2 * OFFSET - SPACING / 2
FREE_PAIR = (ARM, ARM - SPACING)
EYE = hypot(TANGENT, ARM)
CLOCK = -degrees(atan2(ARM, TANGENT))
PLATE = 5
BACK = 6
ALL = tuple(range(0, 360, 60))
TIE_R = 20
DROP = 40
RECESS = 6  # Ø8 washer and socket head, with 1 mm below the head
LOWER_LAND = 2  # extra thickness under the extension ties
# The spring geometry stays in its original local frame.
LIFT = 45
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


def support_plate(*, lower=False):
    """The lowest plate rests on its flat annulus, clear of the screw heads."""
    # Preserve the 11 mm combined grip under every cell on both tiers.
    top = PLATE - DROP if lower else 0
    seat = -BACK - (DROP if lower else 0)
    bottom = seat - RECESS - (LOWER_LAND if lower else 0)
    body = pin(0, 0, bottom, 37.5, top - bottom, 192)
    body -= pin(0, 0, bottom - 1, 15, top - bottom + 2, 144)
    # Open each recess to the edge rather than leaving a thin outer skin.
    pocket = mf.Manifold.batch_hull(
        [
            pin(x, y, bottom - 1, 4.6, seat - bottom + 1, 48)
            for x in (TANGENT, 40)
            for y in PAIR
        ]
    )
    holes = at_pair(pocket) + bolt_pattern(2.25, bottom - 1, top - bottom + 2)
    for angle in STATIONS:
        body -= turn(holes, angle + (60 if lower else 0))
        if lower:
            # Clear the stack washers to the central bore.
            recess = mf.Manifold.batch_hull(
                [pin(x, 0, bottom - 1, 5.1, RECESS + 1, 48) for x in (12, TIE_R)]
            )
            body -= turn(recess, angle)
    return rod_holes(body)


def cell():
    z = PLATE + SPACER
    bar = box(TANGENT, (ARM + PAIR[0]) / 2, z, BAR, CELL_LENGTH, BAR)
    for y in (*PAIR, *FREE_PAIR):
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


def extension():
    """Only the six-drive version needs ties through the two plates."""
    top = PLATE - DROP
    yield "second plate", support_plate(lower=True)
    yield "spacer tube", spacer_tube(top, -BACK - RECESS - top)
    bottom = -DROP - BACK - LOWER_LAND - 1
    for angle in STATIONS:
        screw = pin(TIE_R, 0, bottom, 2, 60) + pin(TIE_R, 0, bottom - 4, 3.5, 4)
        washer = pin(TIE_R, 0, bottom, 4.5, 1) - pin(TIE_R, 0, bottom - 1, 2.2, 3)
        yield f"tie {angle}", turn(screw, angle)
        yield f"tie washer {angle}", turn(washer, angle)
        yield (
            f"anchor {angle}",
            turn(nut(7, 5.6, 3.2, 2.1).translate((TIE_R, 0, 0)), angle),
        )


def wrist_nuts():
    for angle in ALL:
        yield (
            f"wrist nut {angle}",
            turn(nut(5.5, 98.3 + LIFT, 2.4, 1.55).translate((20, 0, 0)), angle + 30),
        )
