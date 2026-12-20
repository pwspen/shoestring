"""Six independent tension carriages indexed by the tube and keyed axial guides."""

import math
from dataclasses import replace

import numpy as np

from robot.arm import catalog, router
from robot.arm.solid import with_mass
from robot.arm.turned import Form, Section

X, Y, Z = np.eye(3)


def form(arm, name, sections, material="petg", mass=None):
    # Solid's bounding-box tensor matches the sheet approximation.
    part = Form(
        name,
        "box",
        (0, 0, 0),
        (0, 0, 0),
        "x",
        material,
        arm.materials[material].density,
        printed=material == "petg",
        sections=tuple(sections),
    )
    lo, hi = np.array(part.geometry.bounding_box()).reshape(2, 3)
    part = replace(part, size=tuple(hi - lo), at=tuple((lo + hi) / 2))
    return with_mass(part, mass) if mass else part


def rod(arm, name, start, end, radius, material="steel", mass=None, bore=0):
    vector = np.subtract(end, start)
    length = np.linalg.norm(vector)
    axis = vector / length
    u = np.cross(axis, Y if abs(axis[1]) < 0.9 else Z)
    u /= np.linalg.norm(u)
    section = Section(
        "new",
        tuple(start),
        tuple(u),
        tuple(axis),
        ((bore, 0), (radius, 0), (radius, length), (bore, length)),
    )
    return form(arm, name, [section], material, mass)


def block(origin, u, v, dims, mode="new"):
    a, b, c = np.array(dims) / 2
    return replace(
        router.rectangle(origin - c * np.cross(u, v), u, v, -a, a, -b, b, 2 * c),
        operation=mode,
    )


def axes(arm, i):
    # Common clocking keeps an exact 60° pitch even with two winder sizes.
    r = np.mean(arm.bank.pitches) / 2
    angle = math.tau * i / arm.bank.count - math.atan2(r, drum_height(arm))
    return Z * math.cos(angle) + Y * math.sin(angle), Y * math.cos(
        angle
    ) - Z * math.sin(angle)


def drum_height(arm):
    s = arm.split
    return (
        s.case_inner
        + catalog.load().motors["sts3215"].body[2]
        + s.winder_gap
        + s.winder_width / 2
    )


def departures(arm):
    """Actual pitch tangents in wrist coordinates, in routing.outlets order."""
    at = (arm.split.spindle - arm.links["forearm"].length) * X
    points = []
    for i in (0, 2, 4, 1, 5, 3):
        n, t = axes(arm, i)
        points.append(at + drum_height(arm) * n + arm.bank.pitches[i] / 2 * t)
    return np.array(points)


def ends(arm):
    """Inward faces of the stationary end plates."""
    s = arm.split
    motor = catalog.load().motors["sts3215"]
    fit = arm.bank.cradle.fit
    rear = (
        s.spindle - s.travel / 2 + motor.shaft_from_end - motor.body[0] - fit - s.wall
    )
    front = rear + motor.body[0] + 2 * (fit + s.wall) + s.spring_size[2] - s.preload
    return rear, front


def pin_holes(arm):
    return tuple(
        (x + sign * arm.split.collar / 2, 0, arm.split.cross_pin / 2)
        for x, sign in zip(ends(arm), (-1, 1), strict=True)
    )


def keeper(arm, name, point, t, span):
    """Cross screw above the servo, head and locking nut outside the cheeks."""
    b = catalog.load().bolts["m2"]
    length = catalog.pick(b.lengths, span + b.nyloc + 2 * b.pitch)
    root = point - t * span / 2
    yield rod(
        arm,
        name + "_bolt",
        root,
        root + t * length,
        b.diameter / 2,
        mass=length * b.mass_per_metre,
    )
    yield rod(
        arm, name + "_head", root - t * b.head[1], root, b.head[0] / 2, mass=b.head_mass
    )
    # The compression sleeve sets cheek spacing and spreads the case reaction.
    half = span / 2 - arm.split.wall
    yield rod(
        arm,
        name + "_sleeve",
        point - half * t,
        point + half * t,
        arm.split.keeper_od / 2,
        "aluminium",
        bore=b.clearance / 2,
    )
    tip = root + t * span
    yield rod(
        arm,
        name + "_nyloc",
        tip,
        tip + t * b.nyloc,
        b.nut[0] / math.sqrt(3),
        bore=b.diameter / 2,
    )


def carriage(arm, prefix, n, t, rear, front):
    """Drop the case into the shoe radially, then fit both cross screws."""
    s = arm.split
    w = s.wall
    fit = arm.bank.cradle.fit
    _, width, depth = catalog.load().motors["sts3215"].body
    side = width / 2 + fit
    top = s.case_inner + depth + fit
    base = s.case_inner - fit
    length = front - rear
    x = (front + rear) / 2
    h = s.rail_radius
    bolt = catalog.load().bolts["m2"]
    lock = top + s.keeper_od / 2
    od, inner, free = s.spring_size
    # Two bearing lands conform to the round tube. The narrower inboard
    # ends leave space for the adjacent carriage in the same axial plane.
    foot = s.shoe_width / 2
    outer = side + w
    bottom = arm.tube.outer / 2 - w
    lip = s.spring_radius + od / 2 + w
    edge = base + 3 * w
    pieces = []
    for sign in (-1, 1):
        start = rear if sign < 0 else front - w
        end = edge + w if sign < 0 else lip
        profile = (
            (-foot, bottom),
            (foot, bottom),
            (foot, base),
            (outer, edge),
            (outer, end),
            (-outer, end),
            (-outer, edge),
            (-foot, base),
        )
        pieces.append(
            Section("new" if sign < 0 else "join", X * start, t, n, profile, w)
        )
        if sign < 0:
            # Side beams join the two end fences above the case corners.
            for y in (-1, 1):
                pieces.append(
                    block(
                        X * x + t * y * (side + w / 2) + n * (edge + lip) / 2,
                        X,
                        t,
                        (length, w, lip - edge),
                        "join",
                    )
                )
        land = w * 4
        centre = rear + land / 2 if sign < 0 else front - land / 2
        pieces.append(
            block(
                X * centre + n * (bottom + base) / 2,
                X,
                t,
                (land, 2 * foot, base - bottom),
                "join",
            )
        )
    pieces.append(
        router.cylinder(
            "cut",
            np.zeros(3),
            t,
            X,
            arm.tube.outer / 2 + arm.bank.guide.play,
            rear - w,
            front + w,
        )
    )
    # Keeper uprights end aft of the largest rotating flange.
    for j, delta in enumerate(s.keepers):
        at = rear + w + fit + delta
        b = lock + bolt.clearance / 2 + w
        for y in (-1, 1):
            pieces.append(
                block(
                    X * at + t * y * (side + w / 2) + n * (lip + b - w) / 2,
                    X,
                    t,
                    (bolt.clearance + 2 * w, w, b - lip + w),
                    "join",
                )
            )
        point = X * at + n * lock
        pieces.append(
            router.cylinder(
                "cut", point, X, t, bolt.clearance / 2, -outer - w, outer + w
            )
        )
        yield from keeper(arm, prefix + f"keeper{j}", point, t, 2 * outer)
    # Continuous square tunnel. The extra nose bottoms at full stroke,
    # independently of coil bind or friction on the case.
    rail = n * h + t * s.rail_offset
    size = s.rail + 2 * (arm.bank.guide.play + w)
    tip = front + free - s.preload - s.travel
    extent = s.rail_offset + size / 2 - side
    pieces.append(
        block(
            X * x + n * h + t * (side + extent / 2),
            X,
            t,
            (length, extent, size),
            "join",
        )
    )
    pieces.append(
        block(
            X * (front + tip - w) / 2 + rail,
            X,
            t,
            (tip - front + w, size, size),
            "join",
        )
    )
    clear = s.rail + 2 * arm.bank.guide.play
    pieces.append(
        block(
            rail + X * (rear + tip) / 2, X, t, (tip - rear + 2 * w, clear, clear), "cut"
        )
    )
    # Pilot the ends of the compression spring on both seats.
    pieces.append(
        router.cylinder(
            "join",
            front * X + s.spring_radius * n,
            t,
            X,
            inner / 2 - arm.bank.guide.play,
            -w,
            inner,
        )
    )
    d, _ = arm.bank.guide.magnet
    pieces.append(
        block(
            (front + (s.travel + d - w) / 2) * X + (lip - w / 2) * n,
            X,
            t,
            (s.travel + d + w, d, w),
            "join",
        )
    )
    yield form(arm, prefix + "carriage", pieces)


def station(arm, i, travel):
    s = arm.split
    motor = catalog.load().motors["sts3215"]
    length, _, depth = motor.body
    n, t = axes(arm, i)
    r = arm.bank.pitches[i] / 2
    x = s.spindle + travel - s.travel / 2
    prefix = f"slide{i + 1}_"
    back, end = ends(arm)
    rear = back + travel
    front = end - s.spring_size[2] + s.preload + travel
    origin = (x + motor.shaft_from_end - length / 2) * X + (
        s.case_inner + depth / 2
    ) * n
    yield form(
        arm, prefix + "STS3215", [block(origin, X, t, motor.body)], "motor", motor.mass
    )
    spindle = x * X + (s.case_inner + depth) * n
    half = s.winder_width / 2
    root = r - arm.tendon.line / 2
    lip = r + s.lip
    start = x * X + drum_height(arm) * n
    bore = motor.horn.diameter / 2
    profile = (
        (bore, -half),
        (lip, -half),
        (lip, s.lip - half),
        (root, s.lip - half),
        (root, half - s.lip),
        (lip, half - s.lip),
        (lip, half),
        (bore, half),
    )
    yield form(arm, prefix + "winder", [Section("new", start, X, n, profile)])
    yield rod(arm, prefix + "horn", spindle, start + n * half, bore, "aluminium")
    yield from carriage(arm, prefix, n, t, rear, front)
    rail = s.rail_radius * n + s.rail_offset * t
    span = end - back + 2 * (s.rail_seat - arm.bank.guide.play)
    yield form(
        arm,
        prefix + "guide",
        [block(rail + X * (back + end) / 2, X, t, (span, s.rail, s.rail))],
        "aluminium",
    )
    h = s.spring_radius
    od, id_, _ = s.spring_size
    yield rod(
        arm,
        prefix + "spring",
        front * X + h * n,
        end * X + h * n,
        od / 2,
        "steel",
        s.spring_mass,
        id_ / 2,
    )
    d, l = arm.bank.guide.magnet
    w = s.wall
    pos = (front + s.travel + d / 2) * X + (h + od / 2) * n
    pos = pos + n * w
    yield rod(arm, prefix + "magnet", pos + l * n, pos, d / 2, "magnet")
    reader = pos + (s.travel / 2 - travel) * X + (l + w) * n
    yield form(arm, prefix + "Hall", [block(reader, X, t, (s.travel + d, d, w))], "pcb")


def components(arm):
    s = arm.split
    for i in range(arm.bank.count):
        yield from station(arm, i, s.travel / 2)
    ri = arm.tube.outer / 2
    ro = math.hypot(s.rail_radius, s.rail_offset) + s.rail / 2 + s.wall * 2
    for name, sign, (x, _, r) in zip(
        ("rear", "front"), (-1, 1), pin_holes(arm), strict=True
    ):
        edge = x - sign * s.collar / 2
        pieces = [
            Section(
                "new",
                X * x,
                Y,
                X,
                (
                    (ri, -s.collar / 2),
                    (ro, -s.collar / 2),
                    (ro, s.collar / 2),
                    (ri, s.collar / 2),
                ),
            )
        ]
        for i in range(arm.bank.count):
            n, t = axes(arm, i)
            rail = s.rail_radius * n + s.rail_offset * t
            size = s.rail + 2 * arm.bank.guide.play
            pieces.append(
                block(
                    rail + X * (edge + sign * (s.rail_seat - s.wall) / 2),
                    X,
                    t,
                    (s.rail_seat + s.wall, size, size),
                    "cut",
                )
            )
            radial, offset, diameter = s.plate_relief
            pieces.append(
                router.cylinder(
                    "cut",
                    X * x + radial * n + offset * t,
                    t,
                    X,
                    diameter / 2,
                    -s.collar,
                    s.collar,
                )
            )
            if sign > 0:
                od, inner, free = s.spring_size
                d, magnet = arm.bank.guide.magnet
                pieces.append(
                    router.cylinder(
                        "join",
                        edge * X + s.spring_radius * n,
                        t,
                        X,
                        inner / 2 - arm.bank.guide.play,
                        -inner,
                        s.wall,
                    )
                )
                # Support the fixed Hall strip above the travelling magnet.
                roof = s.spring_radius + od / 2 + 3 * s.wall + magnet
                span = free - s.preload - s.travel
                pieces.append(
                    block(
                        (edge + s.wall / 2) * X + ro * n,
                        X,
                        t,
                        (s.wall, d, 2 * (roof + s.wall - ro)),
                        "join",
                    )
                )
                pieces.append(
                    block(
                        (edge - (span - s.wall) / 2) * X + (roof + s.wall / 2) * n,
                        X,
                        t,
                        (span + s.wall, d, s.wall),
                        "join",
                    )
                )
        pieces.append(router.cylinder("cut", X * x, Z, Y, r, -ro, ro))
        bulk = form(arm, "slide_" + name + "_bulkhead", pieces)
        # Use annular stock for inertia, excluding the empty bore. The
        # section model still provides the cut volume and print geometry.
        bulk = replace(bulk, shape="tube", size=(ro, ri, s.collar), at=tuple(X * x))
        yield with_mass(bulk, bulk.mass + s.allowance / 2)
        yield rod(
            arm,
            "slide_" + name + "_pin",
            X * x - Y * s.pin_span / 2,
            X * x + Y * s.pin_span / 2,
            r,
        )
