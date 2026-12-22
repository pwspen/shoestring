"""Fixed shoulder box. Coordinates in the cheek drawings are relative to lift."""

import math
from dataclasses import replace

from robot.arm import catalog, hubs
from robot.arm.sheet import Hole, Placed, Sheet, wrap
from robot.arm.solid import Solid, with_mass
from robot.arm.spec import SpecError


def axes(arm):
    b = arm.balance
    box = arm.split.shoulder
    return (-b.spring_back + b.pulley, box.top), (-b.spring_back, box.bottom)


def cheek(arm, layout, plate, lift):
    """Retain the motor arcs and deck pattern, adding a tab for two through bolts."""
    box = arm.split.shoulder
    r = layout.side_half
    x = -box.mount_back - box.margin
    z = min(box.rows) - box.margin
    top = max(box.rows) + box.margin
    if not 0 < top < r or abs(box.rows[0] - box.rows[1]) < 2 * box.margin:
        raise SpecError("invalid bridge rows")
    arc_end = (-math.sqrt(r * r - top * top), top)
    if lift:
        p = -arm.capstan.lift_span
        outline = (
            (r, p),
            (r, 0),
            (0, r),
            arc_end,
            (x, top),
            (x, z),
            (-r, z),
            (-r, p),
            (0, p - r),
        )
        arcs = (None, (0, 0), (0, 0), None, None, None, None, (0, p), (0, p))
    else:
        w = arm.arm.turret_width / 2
        outline = plate.outline[:6] + (arc_end, (x, top), (x, z), (-w, z))
        arcs = plate.arc_centres[:6] + (None,) * 4
    holes = tuple(
        Hole((-box.mount_back, h), catalog.load().bolts["m4"].clearance, note="bridge")
        for h in box.rows
    )
    return replace(plate, outline=outline, arc_centres=arcs, holes=plate.holes + holes)


def supports(arm, layout):
    """Inner faces of the uprights. Their outer faces are flush with both motor plates."""
    boss = catalog.load().motors["gim8108"].boss
    assert boss
    width = arm.split.shoulder.upright[1]
    return layout.elbow_face - boss[1] + width, layout.lift_face + boss[1] - width


def drill_pattern(arm):
    """Through sleeve centres in shoulder coordinates, and sleeve diameters."""
    box = arm.split.shoulder
    upper, lower = axes(arm)
    x = (upper[0] + lower[0]) / 2
    return (
        (upper, box.sleeves[0]),
        (lower, box.sleeves[0]),
        *(((x, h), box.sleeves[1]) for h in box.rows),
    )


def drill_drawing(arm):
    """Broad face of either upright, from the rear bottom corner looking along Y."""
    box = arm.split.shoulder
    depth, _, wall = box.upright
    pattern = drill_pattern(arm)
    rear = pattern[2][0][0] - depth / 2
    bottom = box.bottom - box.land
    height = box.top + box.land - bottom
    return Sheet(
        "upright_drill",
        "",
        wall,
        arm.materials["aluminium"].density,
        ((0, 0), (depth, 0), (depth, height), (0, height)),
        holes=tuple(
            Hole((x - rear, z - bottom), d + box.fit, "plain") for (x, z), d in pattern
        ),
    )


def uprights(arm, layout):
    box = arm.split.shoulder
    stock = catalog.load()
    m4, m6 = stock.bolts["m4"], stock.bolts["m6"]
    pivot = arm.arm.shoulder_height
    alu = arm.materials["aluminium"].density
    depth, width, wall = box.upright
    holes = drill_pattern(arm)
    x = holes[2][0][0]
    bottom, top = box.bottom - box.land, box.top + box.land
    if not (
        0 < 2 * wall < min(depth, width)
        and box.fit > 0
        and all(
            abs(u - x) + (d + box.fit) / 2 + wall < depth / 2
            and bottom + (d + box.fit) / 2 + wall < h < top - (d + box.fit) / 2 - wall
            for (u, h), d in holes
        )
        and box.sleeves[0] > m6.clearance
        and box.sleeves[1] > m4.clearance
        and abs(box.rows[0] - box.rows[1]) > box.sleeves[1] + box.fit
        and min(box.rows) - box.margin > layout.base_z + layout.tb - pivot
        and x + depth / 2 < -box.mount_back - box.margin
    ):
        raise SpecError("invalid upright drilling or bridge mount")
    material = stock.sheets[box.bridge]
    t = material.thickness
    a, b = x - box.margin, -box.mount_back + box.margin
    lo, hi = min(box.rows) - box.margin, max(box.rows) + box.margin
    plate = Sheet(
        "bridge",
        box.bridge,
        t,
        alu,
        ((a, lo), (b, lo), (b, hi), (a, hi)),
        corners=arm.arm.turret_fillet,
        holes=tuple(
            Hole((u, h), m4.clearance) for u in (x, -box.mount_back) for h in box.rows
        ),
    )
    for sign, inner in zip((-1, 1), supports(arm, layout), strict=True):
        outer = inner + sign * width
        tag = f"upright{sign:+d}"
        yield Solid(
            tag,
            "box",
            (depth, width, top - bottom),
            (x, (inner + outer) / 2, pivot + (top + bottom) / 2),
            "z",
            "aluminium",
            alu,
            wall=wall,
            cross_holes=tuple((u, pivot + h, (d + box.fit) / 2) for (u, h), d in holes),
        )
        yield hubs._xz(plate, min(outer, outer + sign * t), (0, pivot), f"_{sign:+d}")
        for i, ((u, h), d) in enumerate(holes):
            bolt = m6 if i < 2 else m4
            yield Solid(
                f"{tag}_sleeve{i}",
                "tube",
                (d / 2, bolt.clearance / 2, width),
                (u, (inner + outer) / 2, pivot + h),
                "y",
                "aluminium",
                alu,
            )
        for i, hole in enumerate(plate.holes):
            u, h = hole.at
            ends = sorted(
                (outer + sign * t, outer - sign * (width if u == x else layout.tb))
            )
            yield from through_tie(arm, f"{tag}_bolt{i}_", u, pivot + h, *ends, m4)


def rib(arm, name, post):
    """One continuous rib from the lower anchor to the return and front guide."""
    box, b = arm.split.shoulder, arm.balance
    (x, z), (u, v) = axes(arm)
    a = box.land
    g = -box.spine
    nose = -b.pulley
    # Dogleg around the full spring OD. Keep the shoulder tube and reference cords
    # on opposite sides of the lift rib even when the upper arm is upright.
    outline = (
        (u - a, v - a),
        (u + a, v - a),
        (g + a, v + a),
        (g + a, post - a),
        (nose + arm.arm.edge, post - a),
        (nose + arm.arm.edge, post + arm.arm.edge),
        (x + a, z + a),
        (x - a, z + a),
        (x - a, z - a),
        (g - a, z - a),
        (g - a, v + a),
        (u - a, v + a),
    )
    stock = catalog.load()
    holes = tuple(Hole(point, box.shaft, "plain", "cross shaft") for point in axes(arm))
    holes += (Hole((nose, post), stock.bolts["m4"].clearance, note="guide pin"),)
    sheet = stock.sheets[box.rib]
    return Sheet(
        name + "_rib",
        box.rib,
        sheet.thickness,
        arm.materials[sheet.material].density,
        outline,
        corners=arm.arm.turret_fillet,
        holes=holes,
    )


def through_tie(arm, prefix, x, z, left, right, bolt):
    """Stock threaded rod, a locknut and one exposed pitch at each end."""
    tail = bolt.nyloc + bolt.pitch
    for key, outer, bore, start, stop in (
        ("rod", bolt.diameter / 2, 0, left - tail, right + tail),
        (
            "nut_left",
            bolt.nut[0] / math.sqrt(3),
            bolt.clearance / 2,
            left - bolt.nyloc,
            left,
        ),
        (
            "nut_right",
            bolt.nut[0] / math.sqrt(3),
            bolt.clearance / 2,
            right,
            right + bolt.nyloc,
        ),
    ):
        yield Solid(
            prefix + key,
            "tube",
            (outer, bore, stop - start),
            (x, (start + stop) / 2, z),
            "y",
            "steel",
            arm.materials["steel"].density,
        )


def hardware(arm, layout):
    b, box = arm.balance, arm.split.shoulder
    stock = catalog.load()
    left, right = supports(arm, layout)
    width = box.upright[1]
    yield from uprights(arm, layout)
    pivot = arm.arm.shoulder_height
    shaft = box.shaft / 2
    upper, lower = axes(arm)
    if not (
        0 < shaft < b.pulley
        and box.land > shaft
        and box.eye > shaft + stock.bolts["m3"].clearance / 2
        and box.running > 0
        and box.back - b.pulley - box.spine > box.land
        and pivot + arm.frame.pan_rise + layout.t + box.bottom - box.land
        > arm.lift_study.clearance
        and box.bottom + box.eye < min(box.top, *arm.split.counterweight.posts)
        and box.top > max(arm.split.counterweight.posts)
        and box.back - box.spine - box.land > b.lift.outer / 2 + b.trial_gap
    ):
        raise SpecError("invalid shoulder box or insufficient spring clearance")
    alu = arm.materials["aluminium"].density
    steel = arm.materials["steel"].density
    end = stock.bolts["m6"]
    for key, (x, z) in (("return", upper), ("anchor", lower)):
        yield Solid(
            key + "_axle",
            "tube",
            (shaft, end.clearance / 2, right - left),
            (x, (left + right) / 2, pivot + z),
            "y",
            "aluminium",
            alu,
        )
        yield from through_tie(
            arm, key + "_", x, pivot + z, left - width, right + width, end
        )
    # A removable collar with a transverse clevis pin above the shaft.
    collar = (
        Hole((0, 0), box.shaft),
        Hole((0, box.eye), stock.bolts["m3"].clearance),
    )
    outline, corners = wrap(collar, arm.arm.edge)
    lug = Sheet(
        "anchor_lug", arm.arm.sheet, layout.t, alu, outline, corners, holes=collar
    )
    pin = stock.bolts["m4"].diameter / 2
    # Every coil lane carries a complete line: rib, front sheave, return and
    # anchor. Twin lanes on the -y side mirror the rib inboard of their line.
    for name, s in (("lift", b.lift), ("crank", b.crank)):
        for i, y in enumerate(s.lanes):
            tag = f"{name}{i}" if s.count > 1 else name
            side = 1 if y >= 0 else -1
            plate = rib(arm, tag, s.minimum)
            face = y - side * (b.beam_width / 2 + box.running)
            yield hubs._xz(
                plate, face - plate.thickness if side > 0 else face, (0, pivot)
            )
            span = plate.thickness + box.running + b.beam_width
            point = (-b.pulley, y, pivot + s.minimum)
            yield Solid(
                tag + "_sheave_axle",
                "cylinder",
                (pin, span, 0),
                (point[0], y + side * (b.beam_width - span) / 2, point[2]),
                "y",
                "steel",
                steel,
            )
            yield Solid(
                tag + "_pulley",
                "tube",
                (b.pulley, pin, b.beam_width),
                point,
                "y",
                "aluminium",
                alu,
            )
            yield Solid(
                tag + "_return",
                "tube",
                (b.pulley, shaft, b.beam_width),
                (upper[0], y, pivot + upper[1]),
                "y",
                "aluminium",
                alu,
            )
            yield hubs._sheet(
                tag + "_lug",
                Placed(lug, "XZ", y - layout.t / 2, (lower[0], pivot + lower[1])),
                alu,
            )
            # Simulated spring mass at its line of action. CAD substitutes the
            # extended envelope, while Rerun draws a live coil.
            yield with_mass(
                Solid(
                    tag + "_eye",
                    "cylinder",
                    (stock.bolts["m3"].diameter / 2, b.beam_width, 0),
                    (lower[0], y, pivot + lower[1] + box.eye),
                    "y",
                    "steel",
                    steel,
                ),
                s.stock.mass,
            )
