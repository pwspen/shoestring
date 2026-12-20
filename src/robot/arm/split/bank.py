"""Direct single-leg tension sensing. Axial slides on two rails per station."""

import math
from dataclasses import replace

import numpy as np

from robot.arm import catalog, router
from robot.arm.solid import Solid, with_mass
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


def radius(arm, index):
    s = arm.split
    depth = catalog.load().motors["sts3215"].body[2]
    r = s.case_inner + depth + s.winder_gap + s.winder_width / 2
    return math.hypot(r, arm.bank.pitches[index] / 2)


def departures(arm):
    """Wrist frame, same order as routing.outlets."""
    from robot.arm import bowden, tripod

    directions = (
        np.array(tripod.eyes(arm) + bowden.ports(arm.tripod)) / arm.tripod.radius
    )
    radii = [radius(arm, i) for i in (0, 2, 4, 1, 5, 3)]
    return np.column_stack(
        (
            np.full(6, arm.split.spindle - arm.links["forearm"].length),
            directions * np.array(radii)[:, None],
        )
    )


def station(arm, i, travel):
    s = arm.split
    motor = catalog.load().motors["sts3215"]
    length, width, depth = motor.body
    r = arm.bank.pitches[i] / 2
    # The drum tangent, rather than the servo centre, points to the port.
    angle = math.tau * i / arm.bank.count - math.asin(r / radius(arm, i))
    n = Z * math.cos(angle) + Y * math.sin(angle)
    t = Y * math.cos(angle) - Z * math.sin(angle)
    x = s.spindle + travel - s.travel / 2
    prefix = f"slide{i + 1}_"
    rear = x + motor.shaft_from_end - length
    centre = rear + length / 2
    wall = s.wall
    origin = centre * X + (s.case_inner + depth / 2) * n
    yield form(
        arm, prefix + "STS3215", [block(origin, X, t, motor.body)], "motor", motor.mass
    )
    spindle = x * X + (s.case_inner + depth) * n
    half = s.winder_width / 2
    root = r - arm.tendon.line / 2
    lip = r + s.lip
    start = spindle + (s.winder_gap + half) * n
    profile = (
        (motor.horn.diameter / 2, -half),
        (lip, -half),
        (lip, s.lip - half),
        (root, s.lip - half),
        (root, half - s.lip),
        (lip, half - s.lip),
        (lip, half),
        (motor.horn.diameter / 2, half),
    )
    yield form(arm, prefix + "winder", [Section("new", start, X, n, profile)])
    yield rod(
        arm,
        prefix + "horn",
        spindle,
        start + n * half,
        motor.horn.diameter / 2,
        "aluminium",
    )
    # Shallow U saddle with two long sliding bores and a front spring land.
    h = s.rail_radius
    b = s.rail_spacing / 2
    outer = b + s.rail / 2 + wall
    tray = [
        block(
            centre * X + (s.case_inner - wall / 2) * n,
            X,
            t,
            (length, width + wall, wall),
        )
    ]
    rails = []
    for sign in (-1, 1):
        offset = sign * (outer + width / 2) / 2
        tray.append(
            block(
                centre * X + sign * (width + wall) / 2 * t + (s.case_inner + h) / 2 * n,
                X,
                t,
                (length, wall, h - s.case_inner),
                "join",
            )
        )
        tray.append(
            block(
                centre * X + offset * t + h * n,
                X,
                t,
                (length, outer - width / 2, 2 * s.collar),
                "join",
            )
        )
        rail = h * n + sign * b * t
        rails.append(rail)
        tray.append(
            router.cylinder(
                "cut",
                rail,
                t,
                X,
                s.rail / 2 + arm.bank.guide.play,
                rear - wall,
                rear + length + wall,
            )
        )
    front = rear + length + wall
    tray.append(
        block(
            (front - wall / 2) * X + h * n,
            X,
            t,
            (wall, width + wall, s.spring_size[0]),
            "join",
        )
    )
    yield form(arm, prefix + "carriage", tray)
    od, id_, free = s.spring_size
    end = front + free - s.preload - travel
    back = rear - travel
    for j, rail in enumerate(rails):
        yield rod(
            arm, prefix + f"guide{j}", rail + back * X, rail + end * X, s.rail / 2
        )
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
    # Outer radial face of the carriage passes over a fixed axial Hall strip.
    d, l = arm.bank.guide.magnet
    pos = (front + s.travel + d) * X + (h + od / 2) * n
    yield form(
        arm,
        prefix + "flag",
        [
            block(
                pos - X * (s.travel + d) / 2 + n * wall / 2,
                X,
                t,
                (s.travel + d + wall, d, wall),
            )
        ],
    )
    pos = pos + n * wall
    yield rod(arm, prefix + "magnet", pos + l * n, pos, d / 2, "magnet")
    reader = pos + (s.travel / 2 - travel) * X + (l + wall) * n
    yield form(
        arm, prefix + "Hall", [block(reader, X, t, (s.travel + d, d, wall))], "pcb"
    )


def components(arm):
    s = arm.split
    motor = catalog.load().motors["sts3215"]
    rear = s.spindle - s.travel / 2 + motor.shaft_from_end - motor.body[0]
    front = rear + motor.body[0] + s.wall + s.spring_size[2] - s.preload
    for i in range(arm.bank.count):
        yield from station(arm, i, s.travel / 2)
    ri = arm.tube.outer / 2
    ro = math.hypot(s.rail_radius, s.rail_spacing / 2) + s.collar
    for name, x in (("rear", rear - s.collar / 2), ("front", front + s.collar / 2)):
        bulk = Solid(
            "slide_" + name + "_bulkhead",
            "tube",
            (ro, ri, s.collar),
            (x, 0, 0),
            "x",
            "petg",
            arm.materials["petg"].density,
            printed=True,
        )
        yield with_mass(bulk, bulk.mass + s.allowance / 2)
