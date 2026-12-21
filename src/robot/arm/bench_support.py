"""Table-clamped support, looking from the lever toward the motor."""

from math import asin, degrees

import manifold3d as mf

from robot.arm import bench
from robot.arm.bench_drive import CLEAR, DEPTH, M4, REAR, SLOT, box, pin

BEARING = bench.STOCK.bearings["625"]
BOLT = bench.STOCK.shoulder_bolts["s5"]
SHOULDER = 12
WIDTH = BEARING.width * 1000
SPACER = (SHOULDER - 2 * WIDTH) / 2
STOP = 37
SLEEVES = (11, 15)


def limit(diameter):
    return 110 - degrees(2 * asin((4.5 + diameter / 2) / (2 * STOP)))


def spacer():
    return pin(0, 0, 0, 4, SPACER) - pin(
        0, 0, -1, BEARING.bore * 500 + 0.12, SPACER + 2
    )


def sleeve(diameter):
    return pin(0, 0, 0, diameter / 2, 5) - pin(0, 0, -1, M4.head[0] * 500 + 0.05, 7)


def support():
    # 34 mm clear lands outside the two webs, 80 mm from table to axis.
    body = box(0, -74, -85, 124, 12, 84)
    body += box(0, -4, -12, 44, 132, 11)
    for s in (-1, 1):
        web = mf.CrossSection([(-70, -69), (-12, -10), (-70, -10)]).extrude(7)
        body += web.transform(
            ((0, 0, 1, s * 26 - 3.5), (1, 0, 0, 0), (0, 1, 0, 0))
        ).translate((-s, 0, 0))
    # Narrow stop screw head bears on the lugs. Feed its nut from the side.
    body -= pin(0, -STOP, -13, CLEAR / 2, 14)
    body -= box(13, -STOP, -9.5, 35, SLOT, DEPTH)
    # Rear bolt access and optional breakout. Keep the slots behind both races.
    front = REAR - SPACER
    back = front - 2 * WIDTH
    body += pin(0, 0, -2, 17, front + 2)
    body -= pin(0, 0, -13, 6.5, back + 13)
    body -= pin(0, 0, back, BEARING.outer * 500 + 0.05, front - back + 1)
    pitch = bench.STOCK.mt6701_pitch * 500
    screw = bench.STOCK.bolts["m2"]
    for sx in (-1, 1):
        for sy in (-1, 1):
            body -= pin(sx * pitch, sy * pitch, -13, screw.clearance * 500, 9)
            body -= box(
                sx * 14,
                sy * pitch,
                -9,
                16,
                screw.nut[0] * 1000 + 0.3,
                screw.nut[1] * 1000 + 0.4,
            )
    body += box(0, 58, -2, 8, 8, 33)
    return body + box(0, 54, 28, 1.2, 5, 3)


def lug():
    return pin(0, 0, 0, 4.5, 21)
