"""Three tangential beams. Station zero pulls along +Z through (EYE, 0)."""

from math import atan2, cos, degrees, hypot, pi, sin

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
POST = 26
POST_R = 31.75
DECK = -BACK - POST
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


def tower():
    body = pin(0, 0, 0, 37.5, PLATE, 192) + pin(0, 0, PLATE, 25, 100, 192)
    # R2.5 root below the beam underside. Clear the fixed-end spacers.
    arc = [
        (27.5 - 2.5 * sin(i * pi / 32), PLATE + 2.5 - 2.5 * cos(i * pi / 32))
        for i in range(17)
    ]
    root = mf.CrossSection([(24, PLATE), *arc, (24, PLATE + 2.5)])
    body += mf.Manifold.revolve(root, quality=192)
    body -= pin(0, 0, -1, 15, 107, 144)
    cuts = bolt_pattern(2.25, -1, 7) + pin(POST_R, 0, -1, 2.25, 7)
    # Flat retains 8 mm of wall on the centre line. M3 insert pilots.
    cuts += box(28, 0, 26, 10, 30, 69)
    cuts += radial(0, 65, 13, 3.6, 13)
    for y, z in MOUNTS:
        cuts += radial(y, z, 16, 2.05, 9)
    for angle in STATIONS:
        body -= turn(cuts, angle)
    for angle in range(30, 360, 60):
        body -= turn(pin(20, 0, 97, 2.05, 9, 48), angle)
    return body


def backer():
    # Continuous inner hoop, mounting spokes and full-depth washer lands.
    body = pin(0, 0, -BACK, 24, BACK, 144)
    spokes = box(27, 0, -BACK, 22, 13, BACK)
    spokes += at_pair(box(27, 0, -BACK, 22, 21, BACK))
    for angle in STATIONS:
        body += turn(spokes, angle)
    body ^= pin(0, 0, -BACK, 37.5, BACK, 192)
    body -= pin(0, 0, -7, 15, 8)
    for angle in STATIONS:
        body -= turn(bolt_pattern(2.25, -7, 8) + pin(POST_R, 0, -7, 2.25, 8), angle)
    return body


def cell():
    z = PLATE + SPACER
    bar = box(TANGENT, (ARM + PAIR[0]) / 2, z, BAR, CELL_LENGTH, BAR)
    for y in (*PAIR, ARM):
        bar -= pin(TANGENT, y, z - 1, 2, BAR + 2, 48)
    return at_pair(bar)


def load_stack():
    """One cell, the two stand-offs and the screw stack under each."""
    yield "beam", cell()
    yield "stop washer", pin(EYE, 0, 7, 4, 1) - pin(EYE, 0, 6, 1.4, 3)
    for i, y in enumerate(PAIR):
        spacer = pin(TANGENT, y, PLATE, 4, SPACER, 48)
        washer = pin(TANGENT, y, -BACK - 1, 4, 1, 48)
        bore = pin(TANGENT, y, -8, 2.2, 18, 48)
        yield f"spacer {i}", at_pair(spacer - bore)
        yield f"washer {i}", at_pair(washer - bore)
        screw = pin(TANGENT, y, -BACK - 5, 3.5, 4, 48)
        screw += pin(TANGENT, y, -BACK - 1, 2, 20, 48)
        yield f"M4x20 {i}", at_pair(screw)


ADAPTER = [(x, y) for x in (31, 68) for y in (-110, -82)]
PROTO = [(x, y) for x in (-71, 13) for y in (-115.5, -51.5)]


def boards():
    """PCB envelopes only, with holes and 6 mm insulating supports."""
    for name, points, width, depth, r in (
        ("Waveshare A", ADAPTER, 42, 33, 1.25),
        ("protoboard", PROTO, 90, 70, 1.6),
    ):
        (left, bottom), (right, top) = points[0], points[-1]
        board = box((left + right) / 2, (top + bottom) / 2, DECK + 6, width, depth, 1.6)
        for i, (x, y) in enumerate(points):
            tool = pin(x, y, DECK - 1, r, 10, 32)
            board -= tool
            yield f"{name} post {i}", pin(x, y, DECK, 2.5, 6, 32) - tool
        yield name, board


def deck():
    z = DECK - 5

    def pad(x, y, r):
        return pin(x, y, z, r, 5, 48)

    hull = mf.Manifold.batch_hull
    # Clamping ears, narrow neck and two banks of through slots for standoffs.
    tray = hull([pad(x, y, 8) for x in (-73, 73) for y in (-114, -53)])
    tray += hull([pad(0, 0, 44), pad(0, -57, 42), pad(-49, 21, 9), pad(49, 21, 9)])
    tray -= pin(0, 0, z - 1, 15, 7)
    for x in (-49, 49):
        tray -= pin(x, 21, z - 1, 2.8, 7, 48)
    for x, y in ADAPTER:
        tray -= pin(x, y, z - 1, 1.25, 7, 32)
    for x in (-71, -61, -51, -41, -17, -7, 3, 13):
        for y in (-103, -64):
            tray -= hull([pin(x, y + dy, z - 1, 1.8, 7, 32) for dy in (-13, 13)])
    post = pin(POST_R, 0, DECK, 5.7, POST) - pin(POST_R, 0, -16, 2.8, 11, 48)
    access = at_pair(hull([pin(TANGENT, y, z - 1, 5, 7) for y in PAIR]))
    for angle in STATIONS:
        tray += turn(post, angle)
        tray -= turn(access, angle)
    return tray


def hold_down():
    yield "post washer", pin(POST_R, 0, PLATE, 4, 1) - pin(POST_R, 0, PLATE - 1, 2.2, 3)
    yield (
        "post screw",
        pin(POST_R, 0, PLATE + 1, 3.5, 4) + pin(POST_R, 0, PLATE - 19, 2, 20),
    )
