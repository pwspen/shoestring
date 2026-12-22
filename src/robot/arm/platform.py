"""Fixed slot-6 pan support. The bench stays one deck thickness below z=0."""

import math
from dataclasses import replace

from robot.arm import catalog, hubs
from robot.arm.sheet import Hole, Placed, Sheet, circle_holes
from robot.arm.solid import Item, Solid, with_mass
from robot.arm.spec import Arm, SpecError


def radius(arm: Arm) -> float:
    """Full-pan bound including the corners of the two rail ends."""
    return max(
        hubs.pan_flange_radius(arm),
        math.hypot(arm.frame.rail_length / 2, 2 * catalog.load().extrusion.pitch),
    )


def _section(length: float, upright: bool) -> Sheet:
    """Nominal slot and tap geometry. Line mass accounts for omitted web voids."""
    stock = catalog.load()
    e = stock.extrusion
    p = e.pitch
    a, b = e.slot / 2, e.pocket / 2
    path = [
        (-a, 0),
        (-a, e.lip),
        (-b, e.lip),
        (-b, e.depth),
        (b, e.depth),
        (b, e.lip),
        (a, e.lip),
        (a, 0),
    ]
    # Walk the four faces counterclockwise, cutting one slot per pitch.
    points = []
    for turn, count, depth in ((1, 2, p / 2), (1j, 1, p), (-1, 2, p / 2), (-1j, 1, p)):
        points.append(turn * complex(-count * p / 2, -depth))
        for i in range(count):
            centre = (i - (count - 1) / 2) * p
            points.extend(turn * complex(centre + x, y - depth) for x, y in path)

    def xy(z):
        return (-z.imag, z.real) if upright else (z.real, z.imag)

    holes = tuple(
        Hole(xy(complex(s * p / 2)), stock.bolts["m5"].tap_drill) for s in (-1, 1)
    )
    profile = Sheet("2040", "", length, 0, tuple(map(xy, points)), holes=holes)
    return replace(profile, density=e.kg_per_m / profile.area)


def _bracket(arm, sign, y, z, name):
    """Stock angle and exposed button heads. Lump hidden nuts into heads."""
    e = catalog.load().extrusion
    leg, width, t = e.angle
    x = sign * e.pitch / 2
    density = arm.materials["aluminium"].density
    angle = Sheet(
        name,
        "",
        width,
        density,
        ((0, 0), (leg, 0), (leg, t), (t, t), (t, leg), (0, leg)),
    )
    yield hubs._sheet(
        name, Placed(angle, "XZ", y - width / 2, (x, z), mirror=sign < 0), density
    )
    d, h = e.button
    for axis, dx, dz in (
        ("x", t + h / 2, e.hole_offset),
        ("z", e.hole_offset, t + h / 2),
    ):
        head = Solid(
            name + "_" + axis,
            "cylinder",
            (d / 2, h, 0),
            (x + sign * dx, y, z + dz),
            axis,
            "steel",
            0,
        )
        yield with_mass(head, e.kit_mass)


def build(arm: Arm) -> list[Solid]:
    stock = catalog.load()
    e = stock.extrusion
    p = e.pitch
    t = hubs.layout(arm).t
    length = arm.frame.rail_length
    height = arm.frame.pan_rise - p
    leg, width, wall = e.angle
    _, carrier = hubs.lift_fastener(arm)
    inner = carrier - arm.capstan.lift_washer - stock.bolts["m3"].head[1]
    if radius(arm) >= inner or length < p + 2 * leg or height < leg or width > p:
        raise SpecError("2040 platform outside lift or bracket clearance")
    if (
        not e.lip < e.screw_length - wall < e.depth
        or not e.flat_head / 2 < t < e.flat_length < height
    ):
        raise SpecError("check bracket screws and upright countersinks")
    pattern = stock.motors["gim8108"].housing_holes
    assert pattern
    m3, m5 = stock.bolts["m3"], stock.bolts["m5"]
    motor = circle_holes(pattern.count, pattern.circle, m3.clearance)
    # A straight driver as wide as the socket head must pass the posts.
    for hole in motor:
        x, y = map(abs, hole.at)
        if math.hypot(max(0, x - p / 2), max(0, y - 2 * p)) <= m3.head[0] / 2:
            raise SpecError("upright blocks pan motor screw")
    countersinks = tuple(
        Hole(
            (0, i * p / 2),
            m5.clearance,
            note="Countersink flush from motor side for M5",
        )
        for i in (-3, -1, 1, 3)
    )
    flange = Sheet(
        "pan_flange",
        arm.arm.sheet,
        t,
        arm.materials["aluminium"].density,
        disc=2 * hubs.pan_flange_radius(arm),
        holes=motor + countersinks,
        note="HOLD verify rear motor pattern. Countersink four M5 flush on top, tap 2040 cores.",
    )
    top = arm.frame.pan_rise - t
    out = [hubs._sheet(flange.name, Placed(flange, "XY", top), flange.density)]
    rail = _section(length, False)
    post = _section(height, True)
    for side in (-1, 1):
        y = side * p
        for kind, placed in (
            ("rail", Placed(rail, "YZ", -length / 2, (y, p / 2 - t))),
            ("post", Placed(post, "XY", p - t, (0, y))),
        ):
            out.append(hubs._sheet(f"pan_{kind}{side:+}", placed, placed.sheet.density))
        for sign in (-1, 1):
            out.extend(_bracket(arm, sign, y / 2, p - t, f"pan_angle{side:+}{sign:+}"))
    for i, hole in enumerate(countersinks):
        screw = Solid(
            f"pan_flat{i}",
            "cylinder",
            (m5.diameter / 2, e.flat_length, 0),
            (*hole.at, arm.frame.pan_rise - e.flat_length / 2),
            "z",
            "steel",
            0,
        )
        out.append(with_mass(screw, m5.mass(e.flat_length)))
    return out


def items(arm: Arm):
    stock = catalog.load()
    e = stock.extrusion
    pattern = stock.motors["gim8108"].housing_holes
    assert pattern
    where = "Pan platform HOLD"
    for length, use in (
        (arm.frame.rail_length, "Anchor to bench"),
        (arm.frame.pan_rise - e.pitch, "Tap both top cores M5"),
    ):
        yield Item(
            f"Slot-6 2040 aluminium extrusion × {length * 1000:g} mm",
            2,
            where + " · " + use,
        )
    yield Item(f"Slot-6 equal angle {e.angle[0] * 1000:g} mm", 4, where)
    yield Item(
        f"M5 × {e.screw_length * 1000:g} button screw with slot-6 slide nut", 8, where
    )
    yield Item(f"M5 × {e.flat_length * 1000:g} countersunk screw", 4, where)
    yield Item(
        "M3 pan housing screw, verify rear pattern and depth", pattern.count, where
    )
