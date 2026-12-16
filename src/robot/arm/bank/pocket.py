"""A drop-in cradle and an independently removable keeper. Local mm."""

from robot.arm import catalog
from robot.arm.bank.bodies import Body

Y = (0, 1, 0)
SLEEVE = 38
STEEL = "#a4bdca"


def screw(name, seat, length, key="m3", axis=(0, 0, 1), tapped=False):
    """Axis points from the tip to the head. Represent tapped threads at minor OD."""
    bolt = catalog.load().bolts[key]
    tip = tuple(p - length * d for p, d in zip(seat, axis, strict=True))
    radius = (bolt.tap_drill if tapped else bolt.diameter) * 500
    return (
        Body(name, STEEL)
        .pin(tip, radius, length, axis=axis)
        .pin(seat, bolt.head[0] * 500, bolt.head[1] * 1000, "head", axis)
    )


def blanks(l, t):
    """Shared blanks for the print and continuous swept-volume checks."""
    length, width, height = l.body
    gap = l.bank.case_gap * 1000
    y = l.v + 10
    top = y + width + gap
    front = t + l.bank.motor_setback * 1000
    back = front + length + 2 * gap
    x = l.u - 4
    wall = 7
    outer = l.face + height + gap
    inner = l.face - gap - 2
    # Small returns on the shoulder constrain lateral movement without
    # crossing the spline end or the connector face at mid-body.
    return {
        "bed": ((x, l.v + 5, t), (9, 5, SLEEVE)),
        "bed extension": (
            (x, l.v + 7.5, t + SLEEVE - 1),
            (9, 2.5, back - t + wall - SLEEVE + 1),
        ),
        "shoulder": ((inner, y - 0.2, front - wall), (outer + 2 - inner, 8, wall)),
        "inner lip": ((inner, y - 0.2, front - 1), (2, 8, 12)),
        "outer lip": ((outer, y - 0.2, front - 1), (2, 8, 12)),
        "front wall": ((l.u + 1, y - 1, front - wall), (7, top - y + 1, wall)),
        "back wall": ((x, y - 1, back), (8, top - y + 1, wall)),
        "strap": ((l.u + 1, top, front - wall), (7, 3, 29)),
        "keeper": ((x, top, front + 15), (8, 3, back + wall - front - 15)),
    }


def holes(blocks):
    for name in ("front wall", "back wall"):
        (left, _, start), (extent, _, width) = blocks[name]
        x = left + extent / 2
        z = start + width / 2
        yield name, x, z


def retain(l, t, slide):
    blocks = blanks(l, t)
    corner, size = blocks.pop("keeper")
    keeper = Body("Keeper", slide.color).box(corner, size)
    keeper.box(*blocks.pop("strap"), "strap")
    for key, (pos, extent) in blocks.items():
        slide.box(pos, extent, key)
    bolt = catalog.load().bolts["m3"]
    for name, x, z in holes(blocks):
        y = corner[1]
        keeper.pin((x, y - 1, z), bolt.clearance * 500, 5, name, Y, True)
        slide.pin((x, y - 11, z), bolt.tap_drill * 500, 12, name + " pilot", Y, True)
        yield screw(
            "Keeper_" + name.split()[0], (x, y + size[1], z), 12, axis=Y, tapped=True
        ).place(l)
    yield keeper.place(l)
