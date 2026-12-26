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


def mount(body, depth):
    """Z=0 touches output boss. Clear existing head and pin projections."""
    from math import pi

    holes = bench.MOTOR.output_holes
    for x, y in bench.circle(holes.count, holes.circle * 500):
        body -= pin(x, y, -1, bench.CLEAR / 2, depth + 2)
        body -= pin(x, y, bench.SEAT, 4.1, depth + 1)
    for x, y in bench.circle(3, holes.circle * 500, pi / 6):
        body -= pin(x, y, -1, 4, 7)
    pitch, d = bench.MOTOR.output_pins
    for x, y in bench.circle(3, pitch * 500, pi / 2):
        body -= pin(x, y, -1, d * 500 + 0.8, 7)
    return body - pin(0, 0, -1, 6.5, 7)


def bolt_y(x, z, span):
    return pin(0, 0, -span, 2.25, 2 * span).rotate((-90, 0, 0)).translate((x, 0, z))
