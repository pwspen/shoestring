"""Print geometry in mm. Straight finger points along X, flexion toward -Y."""

import itertools
from math import asin, cos, pi, radians, sin, sqrt

from manifold3d import CrossSection, OpType
from manifold3d import Manifold as M

from robot.arm import catalog, spec
from robot.arm.finger.geometry import pin

F = spec.load().fingers
PITCH = round(1000 * F.proximal, 4)
TIP = round(1000 * F.distal, 4)
ROOT = F.curl_range[1] - F.curl_range[0]
BEND = 90
M2, M3 = (catalog.load().bolts[k] for k in ("m2", "m3"))
HALF = 6.3
GAP = 4.1
LIP = 11
OFFSET = 6.2
CORD = 1.0  # supplied braid radius
ROUND = 3
BORE = 1.5
TRACK = 7.35
SPOOL = 4.5
FILAMENT = 1.75
LANE = 2.95
BACK = SPOOL + FILAMENT / 2
ROOT_SEATS = (-54, 16)
TIP_SEATS = (-16, 26)
GRIP = 4.25  # half of the clamped length
POST = (-41, -21)
BED = -20


def box(x0, x1, y0, y1, z0, z1):
    return M.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def slab(x0, x1, y0, y1, z):
    return box(x0, x1, y0, y1, -z, z)


def disc(x, y, r, h):
    return pin((x, y), r, -h, h)


def hexagon(bolt, x, y, start, depth, fit=0):
    return M.cylinder(depth, (bolt.nut[0] * 1000 + fit) / sqrt(3), quality=6).translate(
        (x, y, start)
    )


def slot(x, y, travel):
    # Sweep the stop pin, allowing radial play with 0.01 mm end relief for faceting.
    a = radians(travel)
    trim = 2 * asin(0.19 / (2 * TRACK))
    angles = [trim + (a - 2 * trim) * i / 64 for i in range(65)]
    arc = [(x + TRACK * cos(t), y - TRACK * sin(t)) for t in angles]
    return M.batch_boolean(
        [
            (disc(*p, 1.6, 12) + disc(*q, 1.6, 12)).hull()
            for p, q in itertools.pairwise(arc)
        ],
        OpType.Add,
    )


def fork(x, travel):
    ear = disc(x, 0, 10.25, HALF) + slab(x - 14, x, -7, 3, HALF)
    # Retain the nut on the underside. The stop stays inside the cheeks.
    ear += pin((x, 0), 4.7, -9, -6)
    ear -= hexagon(M3, x, 0, -10, 10 - HALF, 0.35)
    ear -= slab(x - LIP, x + 12, -12, 12, GAP)
    return ear - disc(x, 0, 500 * M3.clearance, 11) - slot(x, 0, travel)


def tongue():
    joint = disc(0, 0, SPOOL, 3.8) + slab(0, 13, -4.45, 4.45, 3.8)
    # A central rib and the fork cheeks keep each return in its own lane.
    joint += disc(0, 0, 5.25, 1.7) + slab(0, 11.5, 0, 5.25, 1.7)
    return joint - disc(0, 0, 2.85, 4) - disc(TRACK, 0, 1.38, 4)


def inlet(x, direction):
    # Flared bottom lip, radius 3, tangent to the straight bore.
    outline = [(0, 0), (ROUND, 0)]
    for i in range(25):
        t = i * pi / 48
        outline.append((ROUND * (1 - sin(t)), -BORE - ROUND * (1 - cos(t))))
    mouth = CrossSection([outline[::-1]]).extrude(2 * BORE).translate((0, 0, -BORE))
    if direction < 0:
        mouth = mouth.mirror((1, 0, 0))
    return mouth.translate((x, -OFFSET, 0))


def bore(a, b):
    return pin((0, 0), BORE, a, b).rotate((0, 90, 0)).translate((0, -OFFSET, 0))


def grooves(x, upper):
    # Opposed circular grooves close to a 1.55 mm throat at the hard stop.
    cut = M()
    for z in (-LANE, LANE):
        y = BACK + (-0.275 if upper else 0.275)
        cut += (
            pin((0, 0), 1.05, -GRIP - 1, GRIP + 1)
            .rotate((0, 90, 0))
            .translate((x, y, z))
        )
    return cut


def grip_bore(x):
    return (
        pin((0, 0), 500 * M3.clearance, -4.25, 13)
        .rotate((-90, 0, 0))
        .translate((x, 0, 0))
    )


def cap(x=0):
    top = slab(x - GRIP, x + GRIP, BACK, 12, 5)
    return top - grooves(x, True) - grip_bore(x)


def seat(part, x):
    # Slide an M3 nut in from +Z before fitting the contact sleeve.
    part += slab(x - GRIP, x + GRIP, 3.95, BACK, 5)
    pocket = box(x - 2.925, x + 2.925, -3.5, -0.8, -3.45, 8)
    return part - grooves(x, False) - grip_bore(x) - pocket


def clamp_coupon():
    return seat(slab(-8, 8, -9.2, 4.3, 4.2), 0) - bore(-9, 9)


def foot():
    plate = box(-67, -14, -24, 24, BED, BED + 5)
    plate += box(-62, -15, -9.2, 3.5, BED, -4.2)
    for x in POST:
        plate -= disc(x, 0, 500 * M3.clearance, 22)
        plate -= hexagon(M3, x, 0, BED - 1, -8.4 - BED + 1, 0.35)
    for y in (-17, 17):
        plate -= (disc(-48, y, 2.35, 22) + disc(-33, y, 2.35, 22)).hull()
    return plate


def screw_hole(x):
    return disc(x, -0.5, 500 * M2.clearance, 12)


def frame():
    base = slab(-64, -LIP, -9.2, 4.3, 4.2) + fork(0, ROOT)
    for x in POST:
        base -= disc(x, 0, 500 * M3.clearance, 6)
    return seat(base, ROOT_SEATS[0]) - bore(-66, 0) - inlet(-LIP, -1)


def link(tip):
    end = TIP if tip else PITCH - LIP
    mid = 22 if tip else PITCH / 2
    part = tongue() + slab(LIP, end, -9.2, 4.3, 4.2)
    if tip:
        part = seat(part, TIP_SEATS[1])
    else:
        part = seat(part + fork(PITCH, BEND), ROOT_SEATS[1])
        part = seat(part, PITCH + TIP_SEATS[0])
        part -= inlet(end, -1)
    return part - screw_hole(mid) - bore(0, end + 1) - inlet(LIP, 1)


def sleeve(tip):
    mid = 22 if tip else PITCH / 2
    end = TIP if tip else PITCH - 13
    # Leave the dorsal clamps accessible after fitting the U-section pads.
    pad = slab(13, end, -12, 8.65, 9)
    if tip:
        pad += disc(TIP, -2, 10, 9)
        # End access to the stopper knot.
        pad -= (
            pin((0, 0), 3.65, TIP - 1, TIP + 12)
            .rotate((0, 90, 0))
            .translate((0, -OFFSET, 0))
        )
    pad -= slab(11, end + 0.35, -9.55, 12, 4.5)
    if not tip:
        pad -= slab(PITCH - 15, PITCH, -7.35, 12, 6.65)
    pad -= slab(11, end + 0.35, 3.6, 12, 12)
    pad -= screw_hole(mid) + pin((mid, -0.5), 500 * M2.head[0] + 0.35, 5.8, 11)
    return pad - hexagon(M2, mid, -0.5, -11, 5.2, 0.3)


def spacer():
    return disc(0, 0, 2.6, GAP) - disc(0, 0, 500 * M3.clearance, GAP + 1)


def coupon():
    # Full screw stack, rotating eye and a separate stop-pin gauge.
    plate = slab(-11, 17, -9.2, 9, HALF)
    plate -= slab(-12, 6, -10, 10, GAP)
    plate -= disc(0, 0, 500 * M3.clearance, 10)
    plate += pin((0, 0), 4.7, -9, -6)
    plate -= hexagon(M3, 0, 0, -10, 10 - HALF, 0.35)
    plate -= disc(11, 5, 1.38, 10) + screw_hole(11) + hexagon(M2, 11, -0.5, -9, 5, 0.3)
    return plate - bore(-12, 19)


def coupon_eye():
    return (disc(0, 0, SPOOL, 3.8) + slab(-19, 0, -3, 3, 3.8)) - disc(0, 0, 2.85, 4)
