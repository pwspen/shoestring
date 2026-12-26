"""Arm plane XY, +Y up, Z from lift to capstan, elbow at +X. Units mm."""

from robot.arm import bench
from robot.arm.bench_axle import AXLE
from robot.arm.bench_drive import LINE, box, pin

__all__ = [
    "AXLE",
    "LEAD",
    "LINE",
    "TRAVEL",
    "TUBE",
    "ZERO",
    "D",
    "L",
    "P",
    "R",
    "S",
    "bolt_y",
    "box",
    "housing",
    "mount",
    "mount_holes",
    "pin",
]
P = bench.spec.load().trio
L = 1000 * bench.spec.load().tube.length
TUBE = bench.spec.load().tube.outer * 500
ZERO = (P.track_limit - P.extension) / 2
TRAVEL = (P.track_limit + P.extension) / 720
LEAD = P.lead
D = L + P.seat + P.support_seat
S = bench.BORE / 2 + P.wall
R = bench.MOTOR.housing[0] * 500


def housing():
    from math import pi

    holes = bench.MOTOR.housing_holes
    return list(bench.circle(holes.count, holes.circle * 500, pi / holes.count))


def mount_holes(depth):
    """Drill locations, radii, starts and depths shared by both CAD kernels."""
    from math import pi

    holes = bench.MOTOR.output_holes
    bolts = list(bench.circle(holes.count, holes.circle * 500))
    yield "output", bolts, bench.CLEAR / 2, -1, depth + 2
    yield "seat", bolts, 4.1, bench.SEAT, depth + 1
    yield "head", bench.circle(3, holes.circle * 500, pi / 6), 4, -1, 7
    pitch, d = bench.MOTOR.output_pins
    yield "pin", bench.circle(3, pitch * 500, pi / 2), d * 500 + 0.8, -1, 7
    yield "center", [(0, 0)], 6.5, -1, 7


def mount(body, depth):
    """Z=0 touches output boss. Clear existing head and pin projections."""
    for _, points, radius, z, length in mount_holes(depth):
        for x, y in points:
            body -= pin(x, y, z, radius, length)
    return body


def bolt_y(x, z, span):
    return pin(0, 0, -span, 2.25, 2 * span).rotate((-90, 0, 0)).translate((x, 0, z))
