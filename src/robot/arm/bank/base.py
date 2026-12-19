"""Laser-cut forearm plate and external printed collar, mm."""

import math

from robot.arm import catalog
from robot.arm.bank.bodies import FRAME, METAL, Body, spin
from robot.arm.sheet import Hole, Sheet
from robot.arm.spec import SpecError

FOOT_OFFSET = 6.25
PILOT = 1.25


def feet(l):
    for side in (-1, 1):
        yield (l.exit + l.idler, side * FOOT_OFFSET)


def plate(l):
    """Single source for the DXF and installed CAD blank."""
    m = l.bank.mount
    c = catalog.load()
    stock = c.sheets[m.sheet]
    holes = [Hole((0, 0), m.outlet, note="outlet")]
    anchor = tuple(v * 1000 for v in l.bank.cradle.anchor[:2])
    for i in range(l.bank.count):
        for point in (*feet(l), anchor):
            x, y, _ = spin((*point, 0), l.step * i)
            holes.append(
                Hole(
                    (x / 1000, y / 1000),
                    c.bolts["m3"].clearance,
                    note="anchor" if point == anchor else "m3",
                )
            )
    if (
        min(m.diameter / 2 - math.hypot(*h.at) - h.diameter / 2 for h in holes)
        < stock.min_edge
    ):
        raise SpecError("insufficient plate edge distance")
    return Sheet(
        "Nose",
        m.sheet,
        stock.thickness,
        l.arm.materials[stock.material].density,
        disc=m.diameter,
        holes=tuple(holes),
        note="HOLD laser cut only, through profiles",
    )


def blank(sheet, color, z):
    h = sheet.thickness * 1000
    body = Body(sheet.name, color).pin((0, 0, z), sheet.disc * 500, h)
    for i, hole in enumerate(sheet.holes):
        x, y = (v * 1000 for v in hole.at)
        body.pin((x, y, z - 1), hole.diameter * 500, h + 2, f"through {i}", cut=True)
    return body


def collar(l, plate):
    """Separate print on the tube side, retained by the same idler screws."""
    m = l.bank.mount
    neck, flange, depth, overlap = (v * 1000 for v in m.clamp)
    c = catalog.load()
    band = c.shims["bank_band"]
    if (
        not math.isclose(neck, band.bore * 1000)
        or band.thickness * 1000 >= overlap - depth
    ):
        raise SpecError("clamp band does not fit split neck")
    socket = (l.arm.tube.outer + m.tube_fit) * 500
    if socket >= neck / 2 or m.outlet >= l.arm.tube.outer - 2 * l.arm.tube.wall:
        raise SpecError("check tube fit and tendon passage")
    body = Body("Tube_clamp", FRAME).pin((0, 0, -overlap), neck / 2, overlap)
    body.pin((0, 0, -depth), flange / 2, depth, "mount")
    body.pin((0, 0, -overlap - 1), socket, overlap + 2, "tube", cut=True)
    slot = m.slot * 1000
    body.box(
        (-neck, -slot / 2, -overlap - 1),
        (2 * neck, slot, overlap - depth),
        "slit",
        cut=True,
    )
    for i, hole in enumerate(plate.holes):
        if hole.note == "m3":
            x, y = (v * 1000 for v in hole.at)
            body.pin(
                (x, y, -depth - 1),
                hole.diameter * 500,
                depth + 2,
                f"foot {i}",
                cut=True,
            )
    yield body
    height = band.thickness * 1000
    z = -(overlap + depth + height) / 2
    yield (
        Body("Clamp_band", METAL)
        .pin((0, 0, z), band.outer * 500, height)
        .pin((0, 0, z - 1), neck / 2, height + 2, "inside", cut=True)
    )
