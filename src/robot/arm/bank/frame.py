"""Fixed stack, normal to the tube. Socket and stop faces are normal to the rails."""

import math

import numpy as np

from robot.arm.bank.bodies import Body, spin
from robot.arm.bank.fit import (
    BOARD,
    FORK_HALF_DEPTH,
    FORK_HALF_WIDTH,
    RING,
    SLEEVE,
    SLEEVE_R,
    limits,
)
from robot.arm.bank.layout import Layout

FRAME = "#325572"
ACCENT = "#eb8739"
METAL = "#a4bdca"
BOARD_COLOR = "#11776c"
FRONT = 5
SEAT_RADIUS = 8.5
FLANGE_HOLE = 2.25


def nose_radius(l: Layout):
    """Smallest whole-mm radius supporting all features at the plate face."""
    if l.parallel:
        return math.ceil(math.hypot(*l.point(l.stalk, l.v, 0)[:2]) + 10)
    # Bound the tilted seat's elliptical footprint by its major radius.
    centre = l.point(l.u, l.v, l.along(l.u, FRONT))
    seat = math.hypot(*centre[:2]) + SEAT_RADIUS / l.c
    fork = math.hypot(l.exit + l.idler + FORK_HALF_DEPTH, FORK_HALF_WIDTH)
    flange = l.bank.bolt_circle * 500 + FLANGE_HOLE
    return math.ceil(max(seat, fork, flange) + l.bank.nose_margin * 1000)


def taper(l: Layout):
    """Bound a full roll by r ≤ intercept + slope*z in bank mm.

    Use a virtual slope for straight rails to bound the narrow nose before the slides. Radius minus a linear function attains
    its maximum at a vertex of each swept hull. Rotating any station
    around Z preserves that bound. Check the prints against it on export.
    """
    slope = 0.30 if l.parallel else l.s / l.c
    intercept = nose_radius(l) + (2 if l.parallel else 0)
    for shape in limits(l).values():
        points = l.place(shape).to_mesh().vert_properties[:, :3]
        radii = np.linalg.norm(points[:, :2], axis=1)
        intercept = max(intercept, np.max(radii - slope * points[:, 2]))
    return math.ceil(intercept), slope


def frame(l: Layout, *, single=False):
    if l.parallel:
        from robot.arm.bank import parallel

        return parallel.frame(l)
    b = l.bank
    radius = l.retainer_radius
    rear = b.rear_plate * 1000
    zpcb = b.pcb * 1000
    u, v = l.u, l.v
    front = Body("Nose", FRAME).pin((0, 0, 0), nose_radius(l), FRONT)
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
            at(spin((b.bolt_circle * 500, 0, -1), l.step / 3)),
            FLANGE_HOLE,
            FRONT + 2,
            f"flange {i + 1}",
            cut=True,
        )
        for side in (-1, 1):
            foot = at((l.exit + l.idler, side * 6.25, -1))
            front.pin(foot, 1.7, FRONT + 2, f"fork hole {i} {side}", cut=True)
            front.pin(foot, 3, 4.2, f"recess {i} {side}", cut=True)
        start = l.along(u, 3.5)
        drill(front, "seat", u, v, start, SEAT_RADIUS, l.seat - start, cut=False)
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
            front,
            "rail",
            u,
            v,
            l.rail_ends[0],
            l.rail_diameter / 2 + 0.12,
            l.relaxed + 10,
        )
        drill(front, "tie", u, v, start - 6, 2.2, l.seat - start + 7)
        drill(front, "tie seat", u, v, l.tie_seats[0] - 10, 3.8, 10)
        # A steep rail can put the outer stop lip beyond the plate rim.
        # Inscribe the boss at its farthest section, inside the retainer rim.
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
        tip = l.rail_ends[1]
        drill(
            support, "rail", u, v, stop - 1, l.rail_diameter / 2 + 0.12, tip - stop + 1
        )
        drill(support, "tie", u, v, stop, 2.2, tip - stop + 10)
        drill(support, "nut seat", u, v, l.tie_seats[1], 4.5, 10)
        # The smooth stalk doubles as the torque key. Relieve radially so
        # only rotation about the rail takes up the tangential clearance.
        guide = l.along(l.stalk, rear - 8)
        drill(support, "guide", l.stalk, v, guide, 7.5, 10, cut=False)
        for j, shift in enumerate((0, -0.8, 0.8)):
            drill(
                support,
                f"keyway {j}",
                l.stalk + shift,
                v,
                guide - 1,
                5 + b.guide_gap * 1000,
                22,
            )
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
                l.along(l.wire[0], rear - 13),
                b.wire_diameter * 500 + 1,
                35,
            )
        # Board screws and spacers are attached to the retainer.
        xy = at((70, 14, 0))[:2]
        support.pin(
            (*xy, rear + RING - 0.5),
            4,
            zpcb - BOARD / 2 - rear - RING + 0.5,
            f"board seat {i + 1}",
        )
        for body in [support, pcb]:
            body.pin(
                (*xy, rear - 1),
                1.7 if body is pcb else 1.25,
                zpcb - rear + 3,
                f"board bolt {i + 1}",
                cut=True,
            )
    return [front, support, pcb]
