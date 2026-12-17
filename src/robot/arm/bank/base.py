"""Through-cut rail plate, printed guide frame and external tube clamp, mm."""

import math
from dataclasses import replace

import numpy as np

from robot.arm import catalog
from robot.arm.bank.bodies import Body, spin
from robot.arm.bank.fit import BOARD
from robot.arm.bank.frame import FRAME, METAL
from robot.arm.bank.pocket import SLEEVE
from robot.arm.sheet import Hole, Sheet
from robot.arm.spec import SpecError


def feet(l):
    for side in (-1, 1):
        yield (l.exit + l.idler, side * 6.25)


def plate(l):
    """Single source for the DXF, CAD blank and load screen."""
    m = l.bank.mount
    c = catalog.load()
    stock = c.sheets[m.sheet]
    holes = [Hole((0, 0), m.outlet, note="outlet")]
    for i in range(l.bank.count):
        for point, key in [
            (l.point(l.u, l.v, 0)[:2], "m4"),
            *((p, "m3") for p in feet(l)),
        ]:
            x, y, _ = spin((*point, 0), l.step * i)
            holes.append(Hole((x / 1000, y / 1000), c.bolts[key].clearance, note=key))
    if (
        min(m.diameter / 2 - math.hypot(*h.at) - h.diameter / 2 for h in holes)
        < stock.min_edge
    ):
        raise SpecError("insufficient rail plate edge distance")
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


def guides(l):
    """The idler feet capture the inner tabs. No rail preload through plastic."""
    m = l.bank.mount
    c = catalog.load()
    z = l.plate_top
    web = m.web * 1000
    top = m.guide_top * 1000
    outer = m.diameter * 500
    body = Body("Guide_frame", FRAME).pin((0, 0, z), outer, web)
    body.pin((0, 0, z - 1), m.ring_id * 500, web + 2, "opening", cut=True)
    x, y = l.tip_xy
    tx, ty, _ = l.point(l.u, l.v, 0)
    half = m.tongue_block * 500
    gap = l.bank.guide_gap * 1000
    bx, by = l.board_bolt
    board = l.bank.pcb * 1000 + BOARD / 2
    seat = c.shims["bank_seat"]
    shoulder = l.station + l.seat - seat.thickness * 1000
    end = l.station + l.slider(l.stroke)
    if (
        not l.rail_diameter + m.socket_gap * 1000
        < m.socket_od * 1000
        < seat.bore * 1000
        < (l.spring.outer - 2 * l.spring.wire) * 1000
    ):
        raise SpecError("check printed socket wall, spring and seat IDs")
    for i in range(l.bank.count):
        label = f" {i + 1}"
        for fx, fy in feet(l):
            body.box(
                (fx - 3.25, fy - 2.75, z),
                (m.ring_id * 500 - fx + 7, 5.5, web),
                f"tab {fy}" + label,
            )
            body.pin(
                (fx, fy, z - 1),
                c.bolts["m3"].clearance * 500,
                web + 2,
                f"foot {fy}" + label,
                cut=True,
            )
        body.pin((tx, ty, z), seat.outer * 500, shoulder - z, "seat" + label)
        body.pin(
            (tx, ty, shoulder), m.socket_od * 500, end - shoulder, "socket" + label
        )
        body.box(
            (x - 2 * half, y - half, z), (2 * half, 2 * half, web), "bridge" + label
        )
        body.box(
            (x - half, y - half, z), (2 * half, 2 * half, top - z), "guide" + label
        )
        body.box(
            (x - 5.8, y - 5 - gap, z - 1),
            (11.6, 10 + 2 * gap, top - z + 2),
            "flats" + label,
            cut=True,
        )
        body.box(
            (outer - 3, by - 4, z), (bx + 4 - outer + 3, 8, web), "board arm" + label
        )
        body.box((bx - 4, by - 4, board), (8, 8, z - board), "board support" + label)
        body.pin(
            (bx, by, board - 1),
            c.bolts["m3"].tap_drill * 500,
            z + web - board + 2,
            "printed pilot" + label,
            cut=True,
        )
        body.pin(
            (tx, ty, z - 1),
            (l.rail_diameter + m.socket_gap * 1000) / 2,
            end - z + 2,
            "rail" + label,
            cut=True,
        )
        body.index(l.step)
    return body


def collar(l):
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
    for i, hole in enumerate(plate(l).holes):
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


def flex(l):
    """Integrate a 60 N load at one winding point back to the mounting circle."""
    m = l.bank.mount
    length = l.rail_radius - math.hypot(*next(feet(l)))
    width = m.strip_width * 1000
    h = l.plate_top
    inertia = width * h**3 / 12
    worst = np.zeros(3)
    for travel in (0, l.stroke / 2, l.stroke):
        for wind in (0, l.turns / 2, l.turns):
            start, touch, *_ = l.contacts(travel, wind)
            vector = np.subtract(touch, start)
            force = 60 * vector / np.linalg.norm(vector)
            couple = np.cross(np.subtract(start, (l.u, l.v, h - l.station)), force)
            moment = np.linalg.norm(couple[:2])
            axial = abs(force[2])
            rigidity = 69000 * inertia
            rise = (axial * length / 3 + moment / 2) * length**2 / rigidity
            rotation = (axial * length / 2 + moment) * length / rigidity
            shift = (l.slider(travel) + SLEEVE / 2 + l.station - h) * rotation
            stress = (moment + axial * length) * h / (2 * inertia)
            worst = np.maximum(worst, [rise, shift, stress])
    return worst


def comparison(l):
    for stock in l.bank.mount.gauges:
        mount = replace(l.bank.mount, sheet=stock)
        trial = replace(l, arm=replace(l.arm, bank=replace(l.bank, mount=mount)))
        cases = [flex(trial.channel(i)) for i in range(l.bank.count)]
        yield (
            stock,
            trial.plate_top,
            plate(trial).mass * 1000,
            *(max(column) for column in zip(*cases, strict=True)),
        )


def report(l):
    yield "## Flat plate with one loaded tendon at 60 N"
    yield ""
    yield "| Sheet | mm | Plate g | Seat rise mm | Sleeve shift mm | Bending MPa |"
    yield "|---|---:|---:|---:|---:|---:|"
    for stock, depth, mass, rise, shift, stress in comparison(l):
        yield f"| {stock} | {depth:g} | {mass:.1f} | {rise:.3f} | {shift:.3f} | {stress:.1f} |"
    yield ""
    yield (
        f"Selected {l.bank.mount.sheet}. Assume a {l.bank.mount.strip_width * 1000:g} mm strip fixed at the foot screw circle, E = 69 GPa. "
        "Apply the winding force and its bending moment at the socket. "
        f"Compare the shift from seat rotation with {l.bank.guide_gap * 1000:g} mm guide play per face. "
        "This excludes local holes, rail and clamp flex, load sharing and creep. Verify seat alignment under sustained load."
    )
    yield ""


def fabrication(l):
    m = l.bank.mount
    yield "## Fabrication hold"
    yield ""
    yield f"Laser cut nose.dxf from one Ø{m.diameter * 1000:g} × {l.plate_top:g} mm sheet blank. All cuts go through. Confirm kerf, flatness, hole quality and stock availability."
    yield "Print guide-frame.stl in one piece. The separate tube-clamp.stl sits on the opposite face and shares the idler screws. board.dxf is the unloaded PCB outline."
    yield ""
    yield "Trial steel hardware dimensions in mm, verify stock before ordering."
    for name, label in (
        ("seat", "spring seat"),
        ("stop", "relaxed stop"),
        ("spacer", "nut spacer"),
        ("band", "clamp band"),
    ):
        item = catalog.load().shims["bank_" + name]
        yield f"- {1 if name == 'band' else l.bank.count} × {label}, ID {item.bore * 1000:g}, OD {item.outer * 1000:g}, thickness {item.thickness * 1000:g}"
    yield ""
    yield "Check printed socket creep, plate and tube clamp slip, washer bearing and thread engagement. Wrapped steel bearing shims, annular pulley and spring cassette remain unverified fit envelopes."
    yield ""
