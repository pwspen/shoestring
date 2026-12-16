"""Single repeated station. Fit parts, visual envelopes and running line."""

import math

import numpy as np

from robot.arm import catalog
from robot.arm.bank.bodies import Body
from robot.arm.bank.fit import (
    BOARD,
    FORK_HALF_DEPTH,
    FORK_HALF_WIDTH,
    PAD,
    SLEEVE,
    SLEEVE_R,
)
from robot.arm.bank.frame import ACCENT, FRAME, FRONT, METAL
from robot.arm.bank.layout import Layout
from robot.arm.bank.pocket import retain, screw

DARK = "#202e43"
LINE = "#ffbe4b"
MAGNET = "#ca4854"
X = (1, 0, 0)
Y = (0, 1, 0)


def cartridge(l: Layout, travel: float, turns: float, suffix=""):
    """Local solids rotate into the tilted station before the circular pattern."""
    b = l.bank
    t = l.slider(travel)
    length, width, height = l.body
    u, v = l.u, l.v
    end, tip = l.rail_ends
    head, nut = l.tie_seats
    if l.parallel:
        yield screw(
            "Rail_tie", (u, v, head), nut - head, "m4", (0, 0, -1), tapped=True
        ).place(l)
    else:
        fastener = catalog.load().bolts["m4"]
        height_nut = fastener.nut[1] * 1000
        yield screw(
            "Rail_tie", (u, v, head), nut - head + height_nut + 1.4, "m4", (0, 0, -1)
        ).place(l)
        yield (
            Body("Rail_nut", METAL)
            .pin((u, v, nut), fastener.nut[0] * 1000 / math.sqrt(3), height_nut)
            .pin((u, v, nut - 1), 2.05, height_nut + 2, "thread", cut=True)
            .place(l)
        )
    shaft = l.rail_diameter / 2
    yield (
        Body("Rail", METAL)
        .pin((u, v, end), shaft, tip - end)
        .pin((u, v, end - 1), l.arm.drive.rod[1] * 500, tip - end + 2, "bore", cut=True)
        .place(l)
    )
    yield (
        Body("Spring", ACCENT)
        .pin((u, v, l.seat), l.spring.outer * 500, t - l.seat)
        .pin(
            (u, v, l.seat - 1),
            (l.spring.outer / 2 - l.spring.wire) * 1000,
            t - l.seat + 2,
            "ID",
            cut=True,
        )
        .place(l)
    )
    yield (
        Body("STS3215", DARK)
        .box((l.face, v + 10, t + b.motor_setback * 1000), (height, width, length))
        .place(l)
    )
    md, mh = (1000 * k for k in b.magnet)
    z = l.magnet(travel)
    start = t + SLEEVE - 5
    carrier = Body("Slide", FRAME).pin((u, v, t), SLEEVE_R, SLEEVE)
    yield from retain(l, t, carrier)
    if l.parallel:
        for label, (pos, size) in l.post_arm(t).items():
            carrier.box(pos, size, label)
        carrier.pin((l.stalk, v, z - mh / 2), 5, t - 3 - z + mh / 2, "post")
        carrier.pin(
            (l.stalk, v, z - mh / 2 - 1), md / 2 + 0.1, mh + 1, "magnet seat", cut=True
        )
    else:
        carrier.box((l.stalk, v - 2.5, start), (u - l.stalk, 5, 5), "stalk arm")
        carrier.pin((l.stalk, v, start), 5, z + mh / 2 - start, "stalk")
        carrier.pin(
            (l.stalk, v, z - mh / 2), md / 2 + 0.1, mh + 1, "magnet seat", cut=True
        )
    carrier.pin((u, v, t - 1), shaft + 0.12, SLEEVE + 2, "rail bore", cut=True)
    carrier.pin((u, v, t + 5), shaft + 0.6, SLEEVE - 10, "bore relief", cut=True)
    yield carrier.place(l)
    yield Body("Magnet", MAGNET).pin((l.stalk, v, z - mh / 2), md / 2, mh).place(l)
    wire_z = l.along(l.wire[0], b.pcb * 1000 + BOARD)
    low, high = (
        (l.along(l.wire[0], b.pcb * 1000 - BOARD), t + 6)
        if l.parallel
        else (t - 5, wire_z)
    )
    yield (
        Body("Cable_space", "#a67dc4")
        .pin((*l.wire, low), b.wire_diameter * 500, high - low)
        .place(l)
    )
    horn = l.servo.horn
    assert horn
    w = l.drum(travel)
    yield (
        Body("Spindle", METAL)
        .pin((0, l.axis_v, w), horn.diameter * 500, l.face, axis=X)
        .place(l)
    )
    drum = Body("Winder" + suffix, ACCENT).pin(
        (-l.width / 2, l.axis_v, w), l.radius - l.line / 2, l.width, axis=X
    )
    for i, x in enumerate((-l.width / 2, l.width / 2 - 0.8)):
        drum.pin((x, l.axis_v, w), l.radius + PAD, 0.8, f"lip {i + 1}", X)
    drum.pin(
        (-l.width / 2 - 1, l.axis_v, w),
        horn.diameter * 500 + 0.1,
        l.width + 2,
        "pilot",
        X,
        True,
    )
    yield drum.place(l)

    x = l.exit + l.idler
    z = l.station
    # One removable U fork, feet on the nose. The back strap clears the line.
    depth, width = FORK_HALF_DEPTH, FORK_HALF_WIDTH
    ear = (2 * depth, 3, z + 16 - FRONT)
    fork = Body("Fork", FRAME).box((x - depth, -width, FRONT), ear)
    fork.box((x, -width, z + 14), (depth, 2 * width, 2), "tie")
    fork.box((x - depth, width - ear[1], FRONT), ear, "second ear")
    fork.pin((x, -8, z), 2.6, 16, "axle", Y, True)
    for side in (-1, 1):
        y = 6.25 * side
        fork.box((x - 3.25, y - 2.75, FRONT), (6.5, 5.5, 7), f"foot {side}")
        fork.pin((x, y, FRONT - 1), 1.25, 8, f"pilot {side}", cut=True)
        yield screw(
            "Foot_" + ("A" if side == 1 else "B"),
            (x, y, 3.2),
            8,
            axis=(0, 0, -1),
            tapped=True,
        )
    yield fork
    bearing = catalog.load().bearings["625"]
    radius = bearing.outer * 500
    h = bearing.width * 1000
    wheel = Body("Idler", ACCENT).pin((x, -h / 2, z), l.idler - l.line / 2, h, axis=Y)
    half_gap = 1.4 if l.parallel else 1.1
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
    yield Body("Axle", METAL).pin((x, -7, z), bearing.bore * 500, 14, axis=Y)
    if l.parallel:
        from robot.arm.bank.parallel import seats

        yield from seats(l)
        yield screw(
            "PCB_bolt",
            (*l.board_bolt, b.pcb * 1000 - BOARD / 2),
            6,
            axis=(0, 0, -1),
            tapped=True,
        )
        x, y, _ = l.point(l.stalk, v, 0)
        yield Body("Hall", DARK).box((x + 7.5, y - 1.5, l.hall_z - 0.7), (3, 3, 1.4))
    else:
        yield screw("PCB_bolt", (70, 14, b.pcb * 1000 + BOARD / 2), 8, tapped=True)
        centre = l.point(l.stalk, v, l.along(l.stalk, b.pcb * 1000))
        yield Body("Hall", DARK).box(
            (centre[0] - 1.5, v - 10.5, b.pcb * 1000 + BOARD / 2), (3, 3, 1.4)
        )
    start, contact, *_ = l.path(travel, turns)
    delta = np.subtract(contact, start)
    distance = float(np.linalg.norm(delta))
    yield Body("Tendon" + suffix, LINE).pin(
        start, l.line / 2, distance, axis=tuple(delta / distance)
    )
    yield Body("Outlet", LINE).pin((l.exit, 0, 0), l.line / 2, l.station)


def helix(radius, rise, turns, phase=0):
    a = np.linspace(0, math.tau * turns, math.ceil(48 * turns) + 1)
    return np.column_stack(
        (radius * np.cos(a + phase), radius * np.sin(a + phase), a * rise / math.tau)
    )
