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
    """Continue the motor mounting lands to both cross shafts."""
    box = arm.split.shoulder
    (x, z), (u, v) = axes(arm)
    a = box.land
    r = layout.side_half
    # Preserve the outboard arcs and all motor and deck holes.
    # The open V between the two arms gives access to the springs.
    rear = (
        (x + a, z + a),
        (x - a, z + a),
        (x - a, z - a),
        (-r, 0),
        (u - a, v + a),
        (u - a, v - a),
        (u + a, v - a),
    )
    if lift:
        p = -arm.capstan.lift_span
        front = ((r, p), (r, 0), (0, r))
        centres = (None, (0, 0), None)
        lower = ((-r, p + a), (-r, p), (0, p - r))
        tail = (None, (0, p), (0, p))
    else:
        w = arm.arm.turret_width / 2
        floor = layout.base_z + layout.tb - arm.arm.shoulder_height
        front = ((-w, floor), (w, floor), (r, 0), (0, r))
        centres = (None, None, (0, 0), None)
        lower = ((-w, floor + a),)
        tail = (None,)
    outline = front + rear + lower
    ties = tuple(
        Hole(point, catalog.load().bolts["m6"].clearance, note="cross shaft end")
        for point in axes(arm)
    )
    corners = (
        (0.0,) * len(front)
        + (arm.arm.turret_fillet,) * (len(rear) + 1)
        + (0.0,) * (len(tail) - 1)
    )
    return replace(
        plate,
        outline=outline,
        corners=corners,
        arc_centres=centres + (None,) * len(rear) + tail,
        holes=plate.holes + ties,
    )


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
    boss = stock.motors["gim8108"].boss
    assert boss
    left = layout.elbow_face - boss[1] + layout.tb
    right = layout.lift_face + boss[1] - layout.tb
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
            arm, key + "_", x, pivot + z, left - layout.tb, right + layout.tb, end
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
