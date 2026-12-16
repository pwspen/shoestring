"""Fixed stack, normal to the tube. Socket and stop faces are normal to the rails."""

import math

from robot.arm.bank.bodies import Body, spin
from robot.arm.bank.fit import BOARD, COVER, RING, SLEEVE, SLEEVE_R
from robot.arm.bank.layout import Layout

FRAME = "#325572"
ACCENT = "#eb8739"
METAL = "#a4bdca"
BOARD_COLOR = "#11776c"
FRONT = 5


def frame(l: Layout, *, single=False):
    b = l.bank
    radius = b.diameter * 500 - COVER - 0.5
    rear = b.rear_plate * 1000
    zpcb = b.pcb * 1000
    end = b.length * 1000
    u, v = l.u, l.v
    front = Body("Nose", FRAME).pin((0, 0, 0), radius, FRONT)
    front.pin((0, 0, -1), b.bore * 500, FRONT + 2, "roll interface", cut=True)
    support = Body("Retainer", FRAME).pin((0, 0, rear), radius, RING)
    support.pin((0, 0, rear - 1), 58, RING + 2, "open centre", cut=True)
    pcb = Body("Board", BOARD_COLOR).pin((0, 0, zpcb - BOARD / 2), radius - 2, BOARD)
    pcb.pin((0, 0, zpcb - 2), 44, 4, "centre", cut=True)
    for i in range(1 if single else b.count):

        def at(p, i=i):
            return spin(p, l.step * i)

        axis = at((l.s, 0, l.c))

        def drill(body, label, x, y, z, r, depth, *, cut=True, at=at, axis=axis, i=i):
            body.pin(at(l.point(x, y, z)), r, depth, f"{label} {i + 1}", axis, cut)

        front.pin(
            at((b.bolt_circle * 500, 0, -1)),
            2.25,
            FRONT + 2,
            f"flange {i + 1}",
            cut=True,
        )
        start = l.along(u, 3.5)
        drill(front, "seat", u, v, start, 8.5, l.seat - start, cut=False)
        # The rail sleeve itself bottoms out on this shoulder before coil bind.
        drill(
            front,
            "hard stop",
            u,
            v,
            l.seat - 1,
            5.4,
            l.relaxed - l.stroke + 1,
            cut=False,
        )
        drill(
            front, "rail", u, v, l.seat - 8, l.rail_diameter / 2 + 0.12, l.relaxed + 10
        )
        drill(front, "tie", u, v, start - 6, 2.2, l.seat - start + 7)
        # A steep rail can put the outer stop lip beyond the plate rim.
        # Inscribe the boss at its farthest section, inside the removable cup.
        stop = l.slider(0) + SLEEVE
        last = l.along(u, rear + 2)
        room = radius - math.hypot(*l.point(u, v, last)[:2]) - 0.1
        drill(
            support,
            "stop",
            u,
            v,
            stop,
            min(SLEEVE_R, room),
            last - stop,
            cut=False,
        )
        tip = l.along(u, rear + 1)
        drill(
            support, "rail", u, v, stop - 1, l.rail_diameter / 2 + 0.12, tip - stop + 1
        )
        drill(support, "tie", u, v, stop, 2.2, tip - stop + 10)
        drill(support, "magnet window", l.stalk, v, l.along(l.stalk, rear - 4), 6, 22)
        # Vertical openings follow the projection of the exposed tip during
        # straight axial removal. Leave the chip on the tangential side.
        x = l.point(l.stalk, v, l.along(l.stalk, zpcb))[0]
        start_x = x - BOARD / 2 * l.s / l.c
        end_x = x + (l.stroke / 2 + b.magnet[1] * 500) * l.s
        for k in range(4):
            centre = at((start_x + (end_x - start_x) * k / 3, v, zpcb - 2))
            pcb.pin(centre, 6, 4, f"window {i + 1}.{k + 1}", cut=True)
        for body in [support, pcb]:
            drill(
                body,
                "lead",
                *l.wire,
                l.along(l.wire[0], rear - 4),
                b.wire_diameter * 500 + 1,
                22,
            )
        # Board screws and spacers are attached to the retainer, not the lid.
        xy = at((70, 14, 0))[:2]
        support.pin(
            (*xy, rear + RING - 0.5),
            4,
            zpcb - BOARD / 2 - rear - RING + 0.5,
            f"board seat {i + 1}",
        )
        for body in [support, pcb]:
            body.pin(
                (*xy, rear - 1), 1.7, zpcb - rear + 3, f"board bolt {i + 1}", cut=True
            )
    cover = Body("Cover", "#7296ae").pin((0, 0, FRONT), b.diameter * 500, end - FRONT)
    cover.pin(
        (0, 0, FRONT - 1),
        b.diameter * 500 - COVER,
        end - FRONT - COVER + 1,
        "open cup",
        cut=True,
    )
    return [front, support, pcb, cover]
