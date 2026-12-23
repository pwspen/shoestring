"""Table-clamped support, looking from the lever toward the motor."""

from math import asin, cos, degrees, pi, sin

import manifold3d as mf

from robot.arm.bench_axle import AXLE
from robot.arm.bench_drive import CLEAR, DEPTH, M4, REAR, SLOT, box, pin

STOP = 37
SLEEVES = (11, 15)


def limit(diameter):
    return 110 - degrees(2 * asin((4.5 + diameter / 2) / (2 * STOP)))


def spacer():
    return pin(0, 0, 0, 5.5, AXLE.spacer) - pin(0, 0, -1, 4.15, AXLE.spacer + 2)


def bearing_gauge():
    return pin(0, 0, 0, 15, 9) - pin(0, 0, 2, AXLE.seat, 8) - pin(0, 0, -1, 9, 11)


def shaft_clamp(body):
    # Rear ears flex independently above the bore. Roof relief for horizontal printing.
    body += box(0, 3, -38, AXLE.clamp_width, 28, 27)
    body -= box(0, 10, -39, 1.4, 20, 27)
    # Isolate the two flexing lips from the upright at their front ends.
    body -= box(0, 10, -14, 26, 20, 2)
    for z in AXLE.screws:
        body -= (
            pin(0, 0, -16, CLEAR / 2, 32)
            .rotate((0, 90, 0))
            .translate((0, AXLE.screw_height, z))
        )
    r = AXLE.bore
    body -= pin(0, 0, -39, r, 48)
    roof = mf.CrossSection(
        [(-r / 2**0.5, r / 2**0.5), (r / 2**0.5, r / 2**0.5), (0, 2**0.5 * r)]
    ).extrude(48)
    return body - roof.translate((0, 0, -39))


def shaft_gauge():
    return shaft_clamp(box(0, 3, -12, AXLE.clamp_width, 28, 3))


def sleeve(diameter):
    return pin(0, 0, 0, diameter / 2, 5) - pin(0, 0, -1, M4.head[0] * 500 + 0.05, 7)


def rib():
    """Seven mm web flared with quarter circles into both mating surfaces."""
    half, radius = 3.5, 3
    # Section runs from 2 mm inside the mating surface to the far end.
    angles = [i * pi / 48 for i in range(25)]
    edge = [(half + radius, -2)]
    edge.extend((half + radius * (1 - sin(a)), radius * (1 - cos(a))) for a in angles)
    edge.append((half, 60))
    profile = mf.CrossSection(edge + [(-x, y) for x, y in reversed(edge)]).extrude(60)
    foot = profile.translate((0, -68, -70))
    upright = profile.rotate((-90, 0, 0)).translate((0, -70, -12))
    slope = mf.CrossSection([(-70, -69), (-12, -10), (-70, -10)]).extrude(14)
    return (foot + upright) ^ slope.transform(
        ((0, 0, 1, -7), (1, 0, 0, 0), (0, 1, 0, 0))
    )


def support():
    # 41 mm clear lands outside the fillets, 80 mm from table to axis.
    body = box(0, -74, -85, 124, 12, 84)
    body += box(0, -4, -12, 44, 132, 11)
    web = rib()
    for s in (-1, 1):
        body += web.translate((s * 14.5, 0, 0))
    # Carry the clamp into both ribs without a suspended flat underside.
    gusset = mf.CrossSection([(-36, -11), (-10, -38), (-10, -11)]).extrude(24)
    body += gusset.transform(((0, 0, 1, -12), (1, 0, 0, 0), (0, 1, 0, 0)))
    # Narrow stop screw head bears on the lugs. Feed its nut from the side.
    body -= pin(0, -STOP, -18, CLEAR / 2, 19)
    body -= box(13, -STOP, -9.5, 35, SLOT, DEPTH)
    body += pin(0, 0, -2, 12, REAR - AXLE.spacer + 2)
    body = shaft_clamp(body)
    body += box(0, 58, -2, 8, 8, 33)
    return body + box(0, 54, 28, 1.2, 5, 3)


def lug():
    return pin(0, 0, 0, 4.5, 21)
