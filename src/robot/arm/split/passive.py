"""Bearing-supported winder bank, rear encoder and viscous drag cartridge."""

import math

from robot.arm import catalog
from robot.arm.solid import Solid, with_mass
from robot.arm.spec import SpecError
from robot.arm.split import bank, shaft
from robot.arm.split.bank import X, Y, Z
from robot.arm.turned import Section


def damping(arm):
    """One wetted annulus. Integrate viscous shear over radius, neglect edges."""
    s = arm.split
    a, b = s.oil_band
    return math.pi * s.oil_viscosity * (b**4 - a**4) / (2 * s.oil_gap)


def drag(arm, q, v):
    s = arm.split
    return (
        (damping(arm) + s.bank_drag) * v
        + s.wire_rate * q
        + s.bank_friction * math.tanh(v / s.friction_speed)
    )


def stations(arm):
    s = arm.split
    a, b = bank.ends(arm)
    return a, b + s.sensor_box[0] + s.backing


def races(arm, moving):
    s = arm.split
    bearing = catalog.load().bearings[s.race]
    middle = (bearing.bore + bearing.outer) / 4
    ro, ri = (bearing.outer / 2, middle) if moving else (middle, bearing.bore / 2)
    for side, x in zip(("rear", "front"), stations(arm), strict=True):
        name = f"carrier_{side}"
        if not moving:
            yield shaft.ring(
                arm, name + "_journal", x, x + bearing.width, ri, arm.tube.outer / 2
            )
        part = shaft.ring(
            arm,
            name + ("_outer" if moving else "_inner"),
            x,
            x + bearing.width,
            ro,
            ri,
            "steel",
        )
        yield with_mass(part, bearing.mass / 2)


def fixed(arm):
    yield from races(arm, False)
    s = arm.split
    rear, _ = stations(arm)
    lo, hi, depth = s.encoder_ring
    _, outer = s.oil_band
    base = rear - s.backing
    face = base - s.oil_gap
    x, y, z = s.reader_size
    board = base - depth - s.read_gap
    radius = (lo + hi) / 2
    root = arm.tube.outer / 2
    # Stator shoulder supports the stationary Hall PCB outside the shear gap.
    yield shaft.ring(arm, "damper_stator", board - x, face, outer, root, "petg")
    yield bank.form(
        arm,
        "reader_bracket",
        [
            bank.block(
                X * (board - x - s.wall / 2) + Z * (root + radius + z / 2) / 2,
                X,
                Y,
                (s.wall, y, radius + z / 2 - root),
            )
        ],
        "petg",
    )
    pcb = Solid(
        "bank_encoder", "box", s.reader_size, (board - x / 2, 0, radius), "x", "pcb", 1
    )
    yield with_mass(pcb, s.reader_mass)


def moving(arm):
    s = arm.split
    yield from races(arm, True)
    rear, seat = stations(arm)
    lo, hi, depth = s.encoder_ring
    r = arm.tube.outer / 2 + s.sleeve_gap
    b = catalog.load().bearings[s.race]
    base = rear - s.backing
    yield shaft.ring(
        arm,
        "damper_rotor",
        base,
        rear,
        hi,
        (b.bore + b.outer) / 4 + s.sleeve_gap,
        "petg",
    )
    yield with_mass(
        shaft.ring(arm, "encoder_track", base - depth, base, hi, lo, "magnet"),
        s.encoder_mass,
    )
    _, front = bank.ends(arm)
    # Thin sleeve under the six sensor spaces carries the forward bearing cup.
    outer = b.outer / 2 + s.race_land
    bore = (b.bore + b.outer) / 4 + s.sleeve_gap
    step = seat - s.backing + s.sleeve_gap
    profile = (
        (r, front),
        (r + s.wall, front),
        (r + s.wall, step),
        (outer, step),
        (outer, seat + b.width),
        (b.outer / 2, seat + b.width),
        (b.outer / 2, seat),
        (bore, seat),
        (bore, seat - s.sleeve_gap),
        (r, seat - s.sleeve_gap),
    )
    yield bank.form(arm, "carrier_extension", [Section("new", X * 0, Y, X, profile)])
    # Six radial bridges half a station from each lead, co-rotating with it.
    mid, width, _ = s.closed_face
    start, end = mid - width / 2 - s.backing, mid + width / 2 + s.backing
    angle = math.radians(s.range[1])

    def radius(x):
        return s.landing - (x - mid) * math.tan(angle)

    if not start < seat < seat + b.width < end or start < front + s.sensor_box[0]:
        raise SpecError(
            "strike must cover the outboard bearing beyond the sensor spaces"
        )
    inside = s.landing - s.backing
    rim = Section(
        "new",
        X * 0,
        Y,
        X,
        ((inside, start), (radius(start), start), (radius(end), end), (inside, end)),
    )
    sections = [rim]
    for i in range(arm.bank.count):
        theta = math.tau * (i + 0.5) / arm.bank.count
        n = Z * math.cos(theta) + Y * math.sin(theta)
        sections.append(
            bank.block(
                X * (seat + b.width / 2) + n * (outer + inside + s.wall / 2) / 2,
                X,
                n,
                (b.width, inside + s.wall / 2 - outer, s.spoke_width),
                "join",
            )
        )
    yield bank.form(arm, "closed_strike", sections, kind=bank.Carrier)
