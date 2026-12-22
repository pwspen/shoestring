"""Rigid radial servo carrier and provisional interface to the fixed tube."""

import math
from dataclasses import dataclass, replace
from functools import lru_cache

import numpy as np
import trimesh

from robot.arm import catalog, router
from robot.arm.solid import with_mass
from robot.arm.turned import Form, Section

X, Y, Z = np.eye(3)
FEED_ORDER = (0, 2, 4, 1, 5, 3)


@lru_cache(maxsize=8)
def carrier_properties(geometry):
    # The six tall keeper ears leave most of the bounding box empty.
    data = geometry.to_mesh()
    return trimesh.Trimesh(
        vertices=data.vert_properties[:, :3], faces=data.tri_verts, process=False
    ).mass_properties


@dataclass(frozen=True)
class Carrier(Form):
    @property
    def tensor(self):
        props = carrier_properties(self.geometry)
        return props.inertia * (self.mass / props.mass)


def form(arm, name, sections, material="petg", mass=None, *, kind=Form):
    # Solid's bounding-box tensor matches the sheet approximation.
    part = kind(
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
    for i in FEED_ORDER:
        n, t = axes(arm, i)
        points.append(at + drum_height(arm) * n + arm.bank.pitches[i] / 2 * t)
    return np.array(points)


def ends(arm):
    s = arm.split
    a, b = s.flange_offsets
    return s.spindle + a - s.collar / 2, s.spindle + b + s.collar / 2


def mount(arm):
    """Rotating backbone with a rear bearing pocket and front sensor flange."""
    s = arm.split
    r = arm.tube.outer / 2 + s.sleeve_gap
    b = catalog.load().bearings[s.race]
    rear, front = ends(arm)
    seat = rear + b.width
    profile = (
        (b.outer / 2, rear),
        (b.outer / 2 + s.wall, rear),
        (b.outer / 2 + s.wall, seat + s.wall),
        (r + s.wall, seat + s.wall),
        (r + s.wall, front - s.collar),
        (s.mount_radius, front - s.collar),
        (s.mount_radius, front),
        (r, front),
        (r, seat + s.sleeve_gap),
        ((b.bore + b.outer) / 4 + s.sleeve_gap, seat + s.sleeve_gap),
        ((b.bore + b.outer) / 4 + s.sleeve_gap, seat),
        (b.outer / 2, seat),
    )
    yield Section("new", np.zeros(3), Y, X, profile)
    radius, pitch = s.sensor_bolts
    for i in range(arm.bank.count):
        n, t = axes(arm, i)
        for sign in (-1, 1):
            yield router.cylinder(
                "cut",
                X * front + radius * n + sign * pitch / 2 * t,
                t,
                X,
                catalog.load().bolts["m3"].clearance / 2,
                -2 * s.collar,
                s.wall,
            )


def reservation(arm, i):
    """Mass and swept space only. No sensor mechanism selected."""
    s = arm.split
    n, t = axes(arm, i)
    y, z = s.sensor_centre
    centre = X * (ends(arm)[1] + s.sensor_box[0] / 2) + t * y + n * z
    part = form(
        arm,
        f"bank{i + 1}_sensor_space",
        [block(centre, X, t, s.sensor_box)],
        "pcb",
        s.sensor_mass,
    )
    return replace(part, opacity=0.25)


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


def cradle(arm, i):
    """Insert the case radially, then fit both cross screws."""
    s = arm.split
    w = s.wall
    fit = arm.bank.cradle.fit
    n, t = axes(arm, i)
    motor = catalog.load().motors["sts3215"]
    length, width, depth = motor.body
    rear = s.spindle + motor.shaft_from_end - length - fit - w
    front = s.spindle + motor.shaft_from_end + fit + w
    side = width / 2 + fit
    top = s.case_inner + depth + fit
    base = s.case_inner - fit
    length = front - rear
    x = (front + rear) / 2
    bolt = catalog.load().bolts["m2"]
    lock = top + s.keeper_od / 2
    foot = s.foot_width / 2
    outer = side + w
    bottom = arm.tube.outer / 2 + s.sleeve_gap + w / 2
    lip = base + 8 * w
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
        pieces.append(Section("join", X * start, t, n, profile, w))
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
    screws = []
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
        screws.extend(keeper(arm, f"bank{i + 1}_keeper{j}", point, t, 2 * outer))
    return pieces, screws


def station(arm, i):
    s = arm.split
    motor = catalog.load().motors["sts3215"]
    length, _, depth = motor.body
    n, t = axes(arm, i)
    r = arm.bank.pitches[i] / 2
    x = s.spindle
    prefix = f"bank{i + 1}_"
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
    yield reservation(arm, i)


def components(arm):
    sections = list(mount(arm))
    for i in range(arm.bank.count):
        seat, screws = cradle(arm, i)
        sections.extend(seat)
        yield from screws
        yield from station(arm, i)
    carrier = form(arm, "bank_carrier", sections, kind=Carrier)
    centre = carrier_properties(carrier.geometry).center_mass
    carrier = replace(carrier, at=tuple(centre))
    yield with_mass(carrier, carrier.mass + arm.split.allowance)
    from robot.arm.split import passive

    yield from passive.moving(arm)
