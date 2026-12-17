"""Single repeated station. Fit parts, visual envelopes and running line."""

import math

import numpy as np

from robot.arm import catalog
from robot.arm.bank.bodies import ACCENT, METAL, Body

PAD = 2
DARK = "#202e43"
LINE = "#ffbe4b"
MAGNET = "#ca4854"
X = (1, 0, 0)
Y = (0, 1, 0)


def helix(radius, rise, turns, phase=0):
    a = np.linspace(0, math.tau * turns, math.ceil(48 * turns) + 1)
    return np.column_stack(
        (radius * np.cos(a + phase), radius * np.sin(a + phase), a * rise / math.tau)
    )


def winding(l, z, suffix=""):
    horn = l.servo.horn
    assert horn
    x = l.spindle
    drum = Body("Winder" + suffix, ACCENT).pin(
        (x, -l.width / 2, z), l.radius - l.line / 2, l.width, axis=Y
    )
    for i, y in enumerate((-l.width / 2, l.width / 2 - 0.8)):
        drum.pin((x, y, z), l.radius + PAD, 0.8, f"lip {i + 1}", Y)
    drum.pin(
        (x, -l.width / 2 - 1, z),
        horn.diameter * 500 + 0.1,
        l.width + 2,
        "pilot",
        Y,
        True,
    )
    return drum


def wheel(l, x, z, axle):
    bearing = catalog.load().bearings["625"]
    radius = bearing.outer * 500
    h = bearing.width * 1000
    wheel = Body("Idler", ACCENT).pin((x, -h / 2, z), l.idler - l.line / 2, h, axis=Y)
    half_gap = 1.4
    for i, y in enumerate((-h / 2, half_gap)):
        wheel.pin((x, y, z), l.idler + 0.9, h / 2 - half_gap, f"flange {i + 1}", Y)
    yield wheel.pin(
        (x, -h / 2 - 1, z), radius + l.arm.tendon.seat_fit * 500, h + 2, "seat", Y, True
    )
    yield (
        Body("Bearing", METAL)
        .pin((x, -h / 2, z), radius, h, axis=Y)
        .pin((x, -h / 2 - 1, z), bearing.bore * 500, h + 2, "bore", Y, True)
    )
    yield Body("Axle", METAL).pin((x, -axle / 2, z), bearing.bore * 500, axle, axis=Y)
