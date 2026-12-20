"""Tube-end cartridge. Axial inlets alternate between sheaves and housing stops."""

import math
from dataclasses import replace

import numpy as np

from robot.arm import catalog, claw, idler_support, wrist_joint
from robot.arm.sheet import Hole, Placed, Sheet, wrap
from robot.arm.solid import Solid, with_mass
from robot.arm.spec import SpecError
from robot.arm.turned import Form, Section

X, Y, Z = np.eye(3)


def cylinder(mode, origin, radial, axis, radius, lo, hi):
    return Section(
        mode, origin, radial, axis, ((0, lo), (radius, lo), (radius, hi), (0, hi))
    )


def rectangle(origin, u, v, a, b, c, d, depth):
    return Section("join", origin, u, v, ((a, c), (b, c), (b, d), (a, d)), depth)


def wheel(arm, i, centre, n):
    t = arm.tripod
    half = t.pulley_width / 2
    root = t.cord_bend - arm.tendon.line / 2
    groove = arm.tendon.line / 2 + t.running
    rim = t.cord_bend + t.pulley_lip
    bore = t.pulley_pin / 2 + t.running
    if not bore < root or groove >= half or rim <= root + groove:
        raise SpecError("invalid idler groove")
    section = Section(
        "new",
        centre,
        X,
        n,
        (
            (bore, -half),
            (rim, -half),
            (rim, -groove),
            (root + groove, -groove),
            (root + groove, groove),
            (rim, groove),
            (rim, half),
            (bore, half),
        ),
        arcs=((3, (root + groove, 0), -math.pi),),
    )
    yield Form(
        f"wrist_wheel{i}",
        "box",
        (2 * rim,) * 3,
        tuple(centre),
        "x",
        "acetal",
        arm.materials["acetal"].density,
        sections=(section,),
    )
    end = catalog.load().wrist.pin_length / 2
    if end < half + 2 * t.running + t.pulley_wall:
        raise SpecError("pin must span both cheeks")
    pin = cylinder("new", centre, X, n, t.pulley_pin / 2, -end, end)
    yield Form(
        f"wrist_axle{i}",
        "box",
        (2 * end,) * 3,
        tuple(centre),
        "x",
        "steel",
        arm.materials["steel"].density,
        sections=(pin,),
    )


def stations(arm, eyes):
    """Frames and the two through screws flanking each pulley plane."""
    t = arm.tripod
    clearance = catalog.load().bolts["m3"].clearance
    for eye in eyes:
        r = np.array([0, *eye]) / t.radius
        n = np.cross(X, r)
        pair = tuple(
            Hole(
                tuple((r * t.brace_radius + sign * n * t.brace_pitch / 2)[1:]),
                clearance,
            )
            for sign in (-1, 1)
        )
        yield r, n, pair


def collar(arm, x, eyes):
    """A split clamp behind the cap. Tubing needs no cross drilling."""
    t = arm.tripod
    bolt = catalog.load().bolts["m3"]
    inner = arm.tube.outer / 2 + t.running
    outer = inner + t.collar_wall
    width = t.collar_length
    split = t.collar_split / 2
    ear = t.collar_ear
    radius = t.brace_radius + t.brace_pad
    base = x * X
    shoulder = t.flange - t.ferrule_depth
    # Tabs tie the sleeve to the same six fasteners as the metal cheeks.
    steps = [cylinder("new", base, Y, X, outer, -width, shoulder)]
    for r, n, pair in stations(arm, eyes):
        for hole in pair:
            at = base + [0, *hole.at]
            steps.append(
                cylinder(
                    "join", at, Y, X, t.brace_pad, shoulder - t.brace_pad, shoulder
                )
            )
            steps.append(
                rectangle(
                    at + (shoulder - t.brace_pad) * X,
                    r,
                    n,
                    -t.brace_radius + inner,
                    0,
                    -t.brace_pad,
                    t.brace_pad,
                    t.brace_pad,
                )
            )
            steps.append(
                cylinder(
                    "cut",
                    at,
                    Y,
                    X,
                    bolt.clearance / 2,
                    shoulder - t.brace_pad,
                    shoulder,
                )
            )
    centre = base - width / 2 * X - t.brace_radius * Z
    span = split + ear
    steps.extend(
        (
            rectangle(base - span * Y, X, -Z, -width, 0, inner, radius, 2 * span),
            cylinder("cut", base, Y, X, inner, -width, shoulder),
            Section(
                "cut",
                base - split * Y,
                X,
                -Z,
                ((-width, 0), (shoulder, 0), (shoulder, radius), (-width, radius)),
                2 * split,
            ),
            cylinder("cut", centre, X, Y, bolt.clearance / 2, -span, span),
        )
    )
    yield Form(
        "wrist_collar",
        "box",
        (width + shoulder, 2 * radius, 2 * radius),
        tuple(base - width / 2 * X),
        "x",
        "petg",
        arm.materials["petg"].density,
        printed=True,
        sections=tuple(steps),
    )
    length = catalog.pick(bolt.lengths, 2 * span + bolt.nut[1] + bolt.pitch)
    at = (span, centre[0], centre[2])
    for part in wrist_joint.screw(bolt, "wrist_pinch", at, length, -1):
        yield replace(part, at=(part.at[1], part.at[0], part.at[2]), axis="y")
    nut = wrist_joint.nut(arm, bolt, "wrist_pinch_nut", (-span, *at[1:]), -1)
    yield claw._profile(nut.name, replace(nut.sheet, plane="XZ"), "steel")


def station_bolts(arm, base, i, pair):
    t = arm.tripod
    bolt = catalog.load().bolts["m3"]
    for side, hole in zip((-1, 1), pair, strict=True):
        at = base + [0, *hole.at]
        name = f"wrist_station{i}_{side}"
        length = catalog.pick(
            bolt.lengths,
            t.pulley_wall + t.brace_pad + t.ferrule_depth + bolt.nut[1] + bolt.pitch,
        )
        yield from wrist_joint.screw(
            bolt, name, tuple(at + (t.flange + t.pulley_wall) * X), length, -1
        )
        yield wrist_joint.nut(
            arm,
            bolt,
            name + "_nut",
            tuple(at + (t.flange - t.ferrule_depth - t.brace_pad) * X),
            -1,
        )


def guide(arm, base, eye, i, r, n, pair):
    """The two formed cheeks share the cap screws and trap the guide waist."""
    from robot.arm import fairlead

    t = arm.tripod
    feed = arm.bank.exit_radius
    centre = base + t.pulley_offset * X + (feed + t.cord_bend) * r
    for side, hole in zip((-1, 1), pair, strict=True):
        yield idler_support.cheek(arm, base, i, side, r, n, hole)
    yield from station_bolts(arm, base, i, pair)
    boss, bore = fairlead.bell(arm, eye)
    part = Form(
        f"wrist_exit{i}",
        "box",
        (catalog.load().wrist.eye_od,) * 3,
        tuple(boss.origin),
        "x",
        "alumina",
        arm.materials["alumina"].density,
        sections=(boss, bore),
    )
    wire = math.hypot(t.fan, t.guide_radius - feed) + t.guide + t.anchor
    yield with_mass(part, part.mass + t.wire_density * wire)
    yield from wheel(arm, i, centre, n)


def cartridge(arm, eyes, ports):
    from robot.arm import cardan

    if arm.split.enabled:
        from robot.arm.split import wrist

        yield from wrist.cartridge(arm)
        return

    t = arm.tripod
    x = arm.links["forearm"].length - t.guide - t.fan
    base = x * X
    shoulder = t.flange - t.ferrule_depth
    if not (shoulder > 0 and arm.tendon.line < t.line_bore < t.housing_od):
        raise SpecError("housing needs an axial shoulder")
    frames = list(stations(arm, eyes))
    holes = tuple(h for _, _, pair in frames for h in pair)
    outline, corners = wrap(holes, t.brace_pad, lands=(((0, 0), arm.tube.outer / 2),))
    inlet = cardan.holes(False)
    front = holes + inlet
    for i, point in enumerate(eyes + ports):
        port = np.array(point) * arm.bank.exit_radius / t.radius
        inlet += (Hole(tuple(port), t.line_bore),)
        front += (Hole(tuple(port), t.housing_od + 2 * t.running),)
        length = x + arm.bank.setback
        cord = Solid(
            f"wrist_cord{i}",
            "cylinder",
            (arm.tendon.line / 2, length, 0),
            (x - length / 2, *port),
            "x",
            "urethane",
            0,
        )
        yield with_mass(cord, t.wire_density * length)
    density = arm.materials["aluminium"].density
    rear = Sheet(
        "ferrule_seat", "", shoulder, density, disc=arm.tube.outer, holes=inlet
    )
    cap = Sheet("end_cap", "", t.ferrule_depth, density, outline, corners, holes=front)
    yield claw._profile("wrist_seat", Placed(rear, "YZ", x), "aluminium")
    cover = claw._profile(
        "wrist_cartridge", Placed(cap, "YZ", x + shoulder), "aluminium"
    )
    yield with_mass(
        cover, cover.mass + 3 * (t.housing / 2 + t.ferrule_depth) * t.housing_density
    )
    yield from collar(arm, x, eyes)
    if t.wide:
        from robot.arm import wide_hardware

        yield from wide_hardware.supports(arm, frames)
        return
    for i, (r, n, pair) in enumerate(frames):
        yield from guide(arm, base, eyes[i], i, r, n, pair)
