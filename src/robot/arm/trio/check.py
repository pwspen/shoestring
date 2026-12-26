"""Nominal solid distances. Tool checks follow the unreeved assembly sequence."""

from math import acos, atan2, cos, degrees, sin, tau

import numpy as np

from robot.arm import bench

from . import anchor, envelope, frame, links, socket_field
from .layout import TRAVEL, TUBE, ZERO, D, L, P, R, box, housing, pin


def check_shoulder(parts):
    tools = []

    def test(name, part, tool):
        volume = (part ^ tool).volume()
        if volume > 1e-4:
            raise ValueError(f"{name} blocked by {volume:.3f} mm³")
        tools.append(name)

    for x, y in housing():
        for z in (frame.LEFT - 60, frame.RIGHT + 11):
            test("turret rear", parts["turret"], pin(x, y, z, 4, 49))
    for x, y in bench.circle(6, 12.5):
        test(
            "lift head",
            parts["lift"],
            pin(x, y, P.lift_face + bench.SEAT + 0.01, 4, 110),
        )
        test(
            "pan head",
            parts["turret"],
            pin(x, y, bench.SEAT + 0.01, 4, 160)
            .rotate((-90, 0, 0))
            .translate((0, -P.height, frame.CENTER)),
        )
    for depth in links.STATIONS:
        for side in (-1, 1):
            tool = pin(0, 0, 9.01, 5.5, 42)
            across = tool.rotate((-90 * side, 0, 0))
            test(
                "lift pinch",
                parts["lift"],
                across.translate((P.seat + depth, -P.offset, -29)),
            )
    for z, side in ((frame.LEFT, -1), (frame.RIGHT, 1)):
        low = z if side < 0 else z - frame.BACK + 4.8
        test("housing", parts["turret"], pin(0, 0, low, R, frame.BACK - 4.8))
        # Ø10 harness along the rear of each seat and between bridge posts.
        test("shoulder leads", parts["turret"], links.along(25, z + side * 21, 5, 40))
    if P.base_depth < 15 or parts["lift"].min_gap(parts["pinion"], 4) < 1.9:
        raise ValueError("Flush mounting or pinion clearance lost")
    test(
        "lift tube",
        parts["lift"],
        links.along(P.seat, 0, bench.BORE / 2 - 0.05, L).translate((0, -P.offset, 0)),
    )
    return len(tools)


def check_tools(parts, d):
    tools = []

    def test(name, part, tool):
        volume = (part ^ tool).volume()
        if volume > 1e-4:
            raise ValueError(f"{name} blocked by {volume:.3f} mm³")
        tools.append(name)

    for side in (-1, 1):
        stop = d.anchor(side)
        approach = stop.insertion()
        # Check the approach with the forearm at winding midpoint and the line loose.
        test("rim access", parts["drum"], approach.rotate((0, 0, -ZERO)))
        test("fork access", parts["support"], approach)

    for x, y in housing():
        test("base rear", parts["base"], pin(x, y, -90, 4, 79))
    for x, y in bench.circle(6, 12.5):
        test(
            "drive head",
            parts["pinion"],
            pin(x, y, -65, 4, 65 + P.drive_face - bench.SEAT - 0.01),
        )
    for depth in links.STATIONS:
        for side in (-1, 1):
            tool = pin(0, 0, 9.01, 5.5, 42)
            test(
                "support pinch",
                parts["support"],
                tool.rotate((90 - 90 * side, 0, 0)).translate(
                    (-P.support_seat - depth, -links.PINCH, 0)
                ),
            )
            if d.standoff and side == 1:
                # The nut slides centered between the roof and bearing face
                # before the screw pulls it onto the seat.
                lift_off = (P.nut_slot_height - links.NUT_HEIGHT) / 2
                test(
                    "forearm nut",
                    parts["drum"],
                    links.nut_tool(links.NUT_FLATS, links.NUT_HEIGHT).translate(
                        (P.fore_seat + depth, -d.fore_offset - links.PINCH, lift_off)
                    ),
                )
                continue
            test(
                "forearm pinch",
                parts["drum"],
                tool.rotate((90 - 90 * side, 0, 0)).translate(
                    (P.fore_seat + depth, -d.fore_offset - links.PINCH, 0)
                ),
            )
    for z in links.SCREWS:
        for side in (-1, 1):
            test(
                "shaft pinch",
                parts["support"],
                pin(0, 0, 9.01, 5.5, 42)
                .rotate((-90 * side, 0, 0))
                .translate((17, 0, z)),
            )
    # Check full insertion against the transition webs as well as the bore.
    for name, x, y in (
        ("support", -P.support_seat - L, -P.offset),
        ("drum", P.fore_seat, -d.fore_offset),
    ):
        test(
            name + " tube",
            parts[name],
            links.along(x, 0, bench.BORE / 2 - 0.05, L).translate((0, y, 0)),
        )
    # Carrier plus a 2 mm rear hardware allowance and a trial side lead envelope.
    test("encoder", parts["base"], parts["encoder"].translate((0, 0, -9.46)))
    test("rear screws", parts["base"], box(0, 0, -11.46, 39, 39, 9))
    test("lead", parts["base"], box(0, 39, -11, 16, 50, 8))
    test("bridge channel", parts["bridge"], links.along(25, 10, 5, 40))
    return len(tools) + check_shoulder(parts)


def strand(d, q, s):
    """Round free span, excluding the portion seated on each wheel."""
    a, z = d.edge(s, 1, q)
    _, w = d.edge(s, 2, q)
    a += 2 * tau * q
    x, y = d.r * cos(a), d.r * sin(a)
    v = np.array([D + x, y, w - z])
    length = np.linalg.norm(v)
    return (
        pin(0, 0, 0, d.cord / 2, length, quality=32)
        .rotate((0, degrees(acos(v[2] / length)), degrees(atan2(y, D + x))))
        .translate((x, y, z))
    )


LABELS = [
    "fold_deg",
    "fore_to_stationary",
    "upper_strand",
    "lower_strand",
    "drum_to_support",
    "socket_to_front_cheek",
    "socket_to_rear_cheek",
    "clamp_hardware",
    "stopper_to_free_strand",
]


def fold_limit(d, tube):
    """First contact between the distal tube and upper free span."""

    def gap(fold):
        line = strand(d, (fold - ZERO) / 360, 1)
        return tube.rotate((0, 0, fold)).translate((D, 0, 0)).min_gap(line, 10)

    low, high = 180.0, P.track_limit
    if gap(low) <= 0 or gap(high) > 0:
        raise ValueError("Fold contact outside track range")
    for _ in range(21):
        mid = (low + high) / 2
        if gap(mid) > 0:
            low = mid
        else:
            high = mid
    return low


CONTACT_GAP = 1e-4  # mm


def sweep(d, fore=None, support=None):
    # Measure solid distances up to 10 mm. Enclose hollow tubes and both
    # grooved rims in solid envelopes. Keep the moving neck separate to
    # exclude intentional line-to-groove contacts.
    local = links.support() if support is None else support
    support = local.translate((D, 0, 0))
    lift = links.lift()
    upper = links.along(P.seat, 0, bench.BORE / 2, L).translate((0, -P.offset, 0))
    if fore is None:
        fore = links.forearm(d)
    tube = links.along(P.fore_seat, 0, TUBE, L).translate((0, -d.fore_offset, 0))
    # Evaluate the neck cut once before applying the 246 rigid transforms.
    fore.num_tri()
    shoulder = pin(0, 0, -110, 54, 220)
    rim = pin(
        D,
        0,
        P.rim_low,
        max(2 * d.r + P.groove_wall, d.anchor(1).seat[0] + anchor.KNOT),
        P.rim_high - P.rim_low,
    )
    fixed = (lift, support, upper)
    rear = rim.min_gap(support, 10)
    cheeks = local.split_by_plane((0, 0, 1), 0)
    screws = [body.translate((D, 0, 0)) for body in envelope.screws()]
    clamps = [
        pin(P.fore_seat + station, -d.fore_offset - links.PINCH, -16, 5, 32)
        for station in links.STATIONS
    ]
    knots = [d.anchor(side).knot() for side in (-1, 1)]
    rows = []
    limit = P.rotor_fold if d.standoff else fold_limit(d, tube)
    for fold in [*range(-int(P.extension), int(limit) + 1), limit]:
        moving = [b.rotate((0, 0, fold)).translate((D, 0, 0)) for b in (fore, tube)]
        # Check the stationary support once per cheek. The narrow
        # gap normally bounds the search before distant triangles enter.
        socket = fore.rotate((0, 0, fold))
        lateral = []
        for cheek in cheeks:
            near = socket.min_gap(cheek, 2)
            lateral.append(near if near < 2 else socket.min_gap(cheek, 10))
        gap = min(
            *lateral,
            moving[1].min_gap(support, 10),
            min(m.min_gap(b, 10) for m in moving for b in (lift, upper, shoulder)),
        )
        clear = []
        lines = [strand(d, (fold - ZERO) / 360, s) for s in (1, -1)]
        for line in lines:
            clear.append(min(line.min_gap(b, 10) for b in (*fixed, *moving)))
        bolts = [b.rotate((0, 0, fold)).translate((D, 0, 0)) for b in clamps]
        hardware = min(
            min(b.min_gap(m, 10) for b in screws for m in (*moving, rim, *lines)),
            min(b.min_gap(m, 10) for b in bolts for m in (*fixed, *lines, *screws)),
        )
        knot_gap = min(
            knot.rotate((0, 0, fold - ZERO)).translate((D, 0, 0)).min_gap(line, 10)
            for knot in knots
            for line in lines
        )
        rows.append((fold, gap, *clear, rear, *lateral, hardware, knot_gap))
    # Only the end contacts may close. Check the intended pair at each end.
    flat = fore.rotate((0, 0, -P.extension)).translate((D, 0, 0))
    lower = strand(d, -TRAVEL, -1)
    if flat.min_gap(lower, 1) > 1e-5 or (flat ^ lower).volume() > 1e-4:
        raise ValueError("Extension face missed its tangent")
    if d.standoff:
        upper_line = strand(d, (limit - ZERO) / 360, 1)
        folded = fore.rotate((0, 0, limit)).translate((D, 0, 0))
        if (folded ^ upper_line).volume() > 1e-4:
            raise ValueError("Fold face cuts through strand")
        for contact, (angle, line) in zip(
            socket_field.contacts(d),
            ((-P.extension, lower), (limit, upper_line)),
            strict=True,
        ):
            pad = socket_field.strip(*contact)
            # Use the same depth tolerance as the end-contact check.
            # Integrating mesh roundoff over 208 mm² as lost volume
            # otherwise rejects even sub-micron errors on a flat pad.
            backing = socket_field.strip(*contact, inset=CONTACT_GAP)
            if (backing - fore).volume() > 1e-4 or pad.rotate((0, 0, angle)).translate(
                (D, 0, 0)
            ).min_gap(line, 1) > 1e-5:
                raise ValueError("Missing planar contact area")
    for i, row in enumerate(rows):
        for j, gap in enumerate(row[1:], 1):
            if (i == 0 and j == 3) or (i == len(rows) - 1 and j == 2):
                if gap > CONTACT_GAP:
                    raise ValueError(f"Missing end contact {row}")
            elif gap <= 0:
                raise ValueError(f"Interference {LABELS[j]} at {row}")
    return rows


def lift_sweep(d, parts):
    """Local sweep about the shoulder. Excludes the table, payload and distal link."""
    body = parts["turret"]
    tube = links.along(P.seat, 0, bench.BORE / 2, L).translate((0, -P.offset, 0))
    groups = (
        (parts["lift"], tube),
        *[tuple(strand(d, q, s) for q in (-TRAVEL, 0, TRAVEL)) for s in (-1, 1)],
    )
    result = []
    for angle in range(-45, 91):
        gaps = [
            min(body.min_gap(m.rotate((0, 0, angle)), 10) for m in group)
            for group in groups
        ]
        result.append((angle, *gaps))
    if min(min(row[1:]) for row in result if row[0] >= -35) < 2:
        raise ValueError("Less than 2 mm local clearance in the trial lift sweep")
    return result


def motor_alignment(scene):
    """Measure exported geometry in mm, referenced to opposing output faces."""

    def bounds(name):
        return scene.geometry[name].bounds * 1000

    lift = bounds("lift motor")
    elbow = bounds("elbow motor")
    center = (lift[1, 2] + elbow[0, 2]) / 2
    offsets = {
        name: float(bounds(name)[:, 2].mean() - center)
        for name in (
            "pan motor",
            "upper",
            "forearm",
            "shaft",
            "cord",
        )
    }
    # Center on the actual bearing boss. An optimized socket can be asymmetric.
    drum = scene.geometry["drum"].vertices * 1000
    hub = drum[np.hypot(drum[:, 0] - D, drum[:, 1]) < 12, 2]
    offsets["drum"] = float((hub.min() + hub.max()) / 2 - center)
    # Measure the fork at the shaft clamps, excluding the tube pinch ear.
    vertices = scene.geometry["support"].vertices * 1000
    cheeks = vertices[vertices[:, 0] >= D, 2]
    offsets["support"] = float((cheeks.min() + cheeks.max()) / 2 - center)
    for pair in ("bearing", "shim"):
        offsets[pair] = float(
            (bounds(pair + " -1")[0, 2] + bounds(pair + " 1")[1, 2]) / 2 - center
        )
    offsets["upper to lift axis"] = float(
        bounds("upper")[:, 1].mean() - lift[:, 1].mean()
    )
    if max(map(abs, offsets.values())) > 1e-4:
        raise ValueError(f"Arm alignment lost (mm): {offsets}")
    return offsets
