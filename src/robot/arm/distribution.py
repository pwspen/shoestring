"""Six-line tube end, laser-cut fork and guide faces. Local x=0 at pitch."""

import math
from dataclasses import replace

from robot.arm import bowden, catalog, claw, fairlead, hubs, router, wrist_joint
from robot.arm.sheet import Hole, Placed, Sheet
from robot.arm.spec import SpecError


def slot(y, z, width, height):
    a, b = width / 2, height / 2
    return Sheet(
        "slot",
        "",
        0,
        0,
        outline=((y - a, z - b), (y + a, z - b), (y + a, z + b), (y - a, z + b)),
    )


def adapt(arm, fore):
    """Move the existing external pinch back, retaining the pitch station."""
    t = arm.tripod
    shift = t.guide + t.fan - arm.arm.bracket
    for i, s in enumerate(fore):
        x, y, z = s.at
        if s.name == "tube":
            r, b, length = s.size
            if length - shift <= arm.bank.setback + arm.arm.socket:
                raise SpecError("fan intrudes into roll joint")
            fore[i] = replace(s, size=(r, b, length - shift), at=(x - shift / 2, y, z))
        elif s.name.startswith("yoke_hardware"):
            fore[i] = replace(s, at=(x - shift, y, z))
        elif s.name.startswith("yoke_yoke"):
            p = s.sheet
            seat, *clamp = p.sheet.holes
            bolts = tuple(replace(h, at=(h.at[0] + shift, h.at[1])) for h in clamp)
            a, b, c = [h.at[0] for h in bolts]
            r, n, e = t.hub_radius, t.neck, t.clamp_edge
            top = bolts[0].at[1] + e
            end = t.guide + t.fan
            # Narrow rails let the four diagonal cords pass above and below.
            shoulder = t.guide + t.plate
            top_lug = t.guide_lug + t.guide_lip
            heel = shoulder + t.nut_depth + t.web
            outline = (
                (-r, -r),
                (r, -r),
                (2 * r, -n),
                (shoulder, -n),
                *reversed(wrist_joint.slot(t, shoulder, -t.guide_lug, 1)),
                (shoulder, -top_lug),
                (heel, -top_lug),
                (heel + t.web, -n),
                (end - 2 * t.pulley_offset, -n),
                (end - t.pulley_offset - t.eye, -t.waist),
                (end, -t.waist),
                (b - e, -top),
                (b + e, -top),
                (c + e, n),
                (c + e, top),
                (a - e, top),
                (end, n),
                (heel + t.web, n),
                (heel, top_lug),
                (shoulder, top_lug),
                *reversed(wrist_joint.slot(t, shoulder, t.guide_lug, 1)),
                (shoulder, n),
                (2 * r, n),
                (r, r),
                (-r, r),
            )
            holes = (
                replace(seat, diameter=catalog.load().bearings["625"].outer),
                *bolts,
                Hole((b, 2 * n), 2 * n),
                Hole((b, -t.running), 2 * t.waist),
            )
            part = replace(
                p.sheet,
                name="fan_ear",
                outline=outline,
                windows=(
                    slot(
                        (end - t.pulley_offset * 2 + 2 * r) / 2,
                        0,
                        end - t.pulley_offset * 2 - 2 * r,
                        2 * (n - 2 * t.web),
                    ),
                    slot(
                        end - t.lug[0] / 2,
                        0,
                        t.lug[0] + 2 * t.running,
                        t.lug[2] + 2 * t.running,
                    ),
                ),
                corners=tuple(
                    r if u == -r else e if abs(v) == top else 0 for u, v in outline
                ),
                holes=holes,
            )
            fore[i] = claw._profile(s.name, replace(p, sheet=part), "aluminium")


def lower_levels(t):
    z = (t.cross + t.web) / 2 + t.clearance
    upper = -z - t.web - t.lower_gap
    return upper, upper - 2 * z


def plates(arm, fore, palm, eyes, mount_holes):
    t = arm.tripod
    x = arm.links["forearm"].length
    alu = arm.materials["aluminium"].density
    ports = bowden.ports(t)
    # Six broad spokes, with room for the reader, slots and rim inserts.
    outer = t.radius + t.rim
    outline = []
    moving = []
    for i in range(6):
        a = i * math.pi / 3
        outline.append(
            (
                (t.radius - t.hub_radius) * math.cos(a),
                (t.radius - t.hub_radius) * math.sin(a),
            )
        )
        moving.append((t.spoke_root * math.cos(a), t.spoke_root * math.sin(a)))
        b = a + math.pi / 6
        tip = t.radius + t.port_rim if i % 2 == 0 else outer
        for w in (-t.neck, t.neck):
            moving.append(
                (
                    tip * math.cos(b) - w * math.sin(b),
                    tip * math.sin(b) + w * math.cos(b),
                )
            )
            outline.append(
                (
                    outer * math.cos(b) - w * math.sin(b),
                    outer * math.sin(b) + w * math.cos(b),
                )
            )
    scale = (t.radius - t.cross) / t.radius
    # Leave room at the guide holes for the four clamp heads.
    relief = tuple(
        Hole((y * scale, z * scale), 2 * (t.neck - t.web)) for y, z in eyes + ports
    )
    plate = Sheet(
        "guide",
        "",
        t.plate,
        alu,
        outline=tuple(outline),
        holes=relief,
    )
    w = hubs.layout(arm).t
    windows = tuple(
        slot(
            side * (arm.tube.outer + w) / 2,
            0,
            w + 2 * t.running,
            2 * (t.hub_radius + t.running),
        )
        for side in (-1, 1)
    )
    bolt = catalog.load().bolts["m2"]
    screws = tuple(
        Hole((side * (arm.tube.outer + w) / 2, sign * t.guide_lug), bolt.clearance)
        for side in (-1, 1)
        for sign in (-1, 1)
    )
    for i, hole in enumerate(screws):
        fore.extend(
            wrist_joint.clamp(
                arm,
                f"wrist_guide{i}",
                (x - t.guide, *hole.at),
                -1,
                t.plate,
                vertical=True,
            )
        )
    guide = replace(
        plate,
        holes=plate.holes + screws,
        windows=(
            *windows,
            slot(0, 0, t.cross * 2, t.cross * 2),
            *(fairlead.keyed_seat(t, pt) for pt in eyes),
        ),
    )
    fore.append(
        claw._profile(
            "line_guide", Placed(guide, "YZ", x - t.guide - t.plate), "aluminium"
        )
    )
    z = (t.cross + t.web) / 2 + t.clearance
    slots = [
        slot(sign * t.waist, side * z, t.tab + 2 * t.running, t.web + 2 * t.running)
        for side in (-1, 1)
        for sign in (-1, 1)
    ]
    screws = tuple(Hole((0, side * z), bolt.clearance) for side in (-1, 1))
    anchor = replace(
        plate,
        name="anchor",
        outline=tuple(moving),
        windows=(*slots, *(fairlead.keyhole(t, pt) for pt in eyes)),
        holes=tuple(Hole(pt, t.guide_id) for pt in ports)
        + tuple(
            Hole(
                (
                    y * (t.spoke_root - t.waist) / t.radius,
                    z * (t.spoke_root - t.waist) / t.radius,
                ),
                t.eye,
            )
            for y, z in eyes
        )
        + tuple(replace(h, diameter=2 * t.neck) for h in relief[3:])
        + mount_holes
        + screws,
    )
    palm.append(claw._profile("anchor", Placed(anchor, "YZ", t.anchor), "aluminium"))
    fore.extend(router.cartridge(arm, eyes, ports))
    for i, point in enumerate(eyes):
        fore.extend(fairlead.trumpet(arm, i, point))
        palm.extend(fairlead.anchor(arm, i, point))
