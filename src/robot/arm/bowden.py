"""Constant-length service loops. Tangent arcs screen fit, not elastic equilibrium."""

import math
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from robot.arm import catalog, router, wrist_joint
from robot.arm.sheet import Hole
from robot.arm.solid import with_mass
from robot.arm.spec import SpecError
from robot.arm.turned import Form, Section


def ports(t):
    return [
        (t.radius * math.sin(a), t.radius * math.cos(a))
        for a in (math.pi / 3, -math.pi / 3, math.pi)
    ]


def rotation(pitch, side):
    s, c = math.sin(pitch), math.cos(pitch)
    u, v = math.sin(side), math.cos(side)
    return np.array(((c * v, -c * u, -s), (u, v, 0), (s * v, -s * u, c)))


X, Y, Z = np.eye(3)


def tangents(arm):
    """Cable faces, drum contacts and forward pull paths in plate coordinates."""
    from robot.arm.hand import lower_axis

    t = arm.tripod
    angles = np.radians(t.outlet_angles)
    axis = np.stack((np.cos(angles), -np.sin(angles), np.zeros(3)), axis=1)
    signs = np.array([1, -1, -1])
    centres = np.column_stack(
        (np.full(3, t.rotor_station), signs * arm.claw.offset, [0, 0, lower_axis(arm)])
    )
    contact = centres - np.cross(Z, axis) * signs[:, None] * t.finger_radius
    depth = t.anchor + t.plate + np.asarray(t.outlet_depth)
    span = (contact[:, 0] - depth) / axis[:, 0]
    if np.any(axis[:, 0] <= 0) or np.any(span <= 0):
        raise SpecError("outlet must precede the drum")
    return contact - span[:, None] * axis, contact, axis


def seats(arm):
    face, _, axis = tangents(arm)
    return face - arm.tripod.socket * axis


def feet(arm):
    t = arm.tripod
    face, _, axis = tangents(arm)
    return (face - t.socket / 2 * axis)[:, 1:]


def holes(arm):
    bolt = catalog.load().bolts["m2"]
    return tuple(
        Hole((y, z + sign * arm.tripod.stop_pitch / 2), bolt.clearance)
        for y, z in feet(arm)
        for sign in (-1, 1)
    )


def hand_tangents(arm):
    """Aim from the existing foot centres at R6 pitch circles in the transfer planes."""
    t, f = arm.tripod, arm.fingers
    mid = np.column_stack((t.anchor + t.plate + np.asarray(f.outlet_mid), feet(arm)))
    mid[0, 2] = -f.pocket / 2  # thumb cord runs on the ledge beside the torsion cup
    # Pair and splay use virtual guide circles. The pair enters between
    # the two roots and the lower lead turns toward the inboard tail guide.
    centres = mid.copy()
    centres[:, 0] = (f.station, f.station, f.splay_guide)
    if arm.split.enabled:
        mid[2, 0] += arm.split.splay_extension
        centres[2, 0] += arm.split.splay_extension
    centres[:, 1] = (f.offset, -f.offset, f.knuckle - f.offset)
    delta = centres - mid
    radius = np.array([f.knuckle, -f.knuckle, -t.cord_bend])
    length = np.linalg.norm(delta, axis=1)
    if np.any(length <= abs(radius)):
        raise SpecError("outlet inside drum")
    reach = np.sqrt(length**2 - radius**2)
    axis = (delta * reach[:, None] - np.cross(Z, delta) * radius[:, None]) / length[
        :, None
    ] ** 2
    if np.any(axis[:, 0] <= 0):
        raise SpecError("outlet must precede the drum")
    return mid + t.socket / 2 * axis, mid + reach[:, None] * axis, axis


def sockets(arm, *, jointed=False):
    """Removable ferrule blocks. Shoulder takes housing compression."""
    t = arm.tripod
    bolt = catalog.load().bolts["m2"]
    x = t.anchor + t.plate
    if not (
        0 < t.ferrule_depth < t.socket
        and arm.tendon.line < t.line_bore < t.housing_od < t.socket_od
    ):
        raise SpecError("Bowden seat needs a positive shoulder")
    r = t.socket_od / 2
    w = t.stop_foot
    h = t.stop_pitch / 2 + bolt.nut[0] / 2 + t.clearance
    faces, _, axes = hand_tangents(arm) if jointed else tangents(arm)
    for i, (face, d, (y, z)) in enumerate(zip(faces, axes, feet(arm), strict=True)):
        base = np.array([x, y, z])
        # Flanged foot, narrow pedestal and bored inclined barrel.
        mid = face - d * t.socket / 2
        sections = [
            Section("new", base, Y, Z, ((-r, -h), (r, -h), (r, h), (-r, h)), w),
            router.rectangle(base, Y, Z, -r / 2, r / 2, -r / 2, r / 2, mid[0] - x),
        ]
        if jointed and i == 0:
            # Drop to the thumb groove only after clearing the lower screw head.
            step = w + bolt.head[1] + t.clearance
            if mid[0] <= x + step:
                raise SpecError("thumb outlet pedestal hits screw head")
            sections.append(
                router.rectangle(
                    base + step * X,
                    Y,
                    Z,
                    -r / 2,
                    r / 2,
                    mid[2] - z,
                    r / 2,
                    mid[0] - x - step,
                )
            )
        sections.extend(
            [
                router.cylinder("join", face, Z, d, r, -t.socket, 0),
                router.cylinder(
                    "cut", face, Z, d, t.line_bore / 2, -2 * t.socket, t.socket
                ),
                router.cylinder(
                    "cut",
                    face,
                    Z,
                    d,
                    t.housing_od / 2 + 2 * t.running,
                    -2 * t.socket,
                    -t.socket + t.ferrule_depth,
                ),
            ]
        )
        for j, hole in enumerate(holes(arm)[2 * i : 2 * i + 2]):
            at = (x + w, *hole.at)
            sections.append(
                router.cylinder(
                    "cut",
                    np.array(at),
                    Y,
                    X,
                    hole.diameter / 2,
                    -w - t.running,
                    t.running,
                )
            )
            name = f"ferrule{i}_{j}"
            grip = w + t.plate
            length = catalog.pick(bolt.lengths, grip + bolt.nut[1] + bolt.pitch)
            yield from wrist_joint.screw(bolt, name, at, length, -1)
            yield wrist_joint.nut(arm, bolt, name + "_nut", (t.anchor, *hole.at), -1)
        part = Form(
            f"wrist_socket{i}",
            "box",
            (face[0] - x + r, 4 * r, 2 * h),
            tuple(mid),
            "x",
            "petg",
            arm.materials["petg"].density,
            printed=True,
            sections=tuple(sections),
        )
        yield with_mass(
            part, part.mass + (t.housing / 2 + t.ferrule_depth) * t.housing_density
        )


def parked(arm, i, station):
    t = arm.tripod
    p, _, d = tangents(arm)
    diameter, length = t.nipple
    for label, material, r, start, end in (
        ("cord", "urethane", arm.tendon.line / 2, 0, t.pigtail),
        ("stop", "steel", diameter / 2, t.pigtail - length, t.pigtail),
    ):
        bore = arm.tendon.line / 2 if label == "stop" else 0
        section = Section(
            "new", p[i], Z, d[i], ((bore, start), (r, start), (r, end), (bore, end))
        )
        yield Form(
            f"port{station}_{label}",
            "box",
            (end - start, 2 * r, 2 * r),
            tuple(p[i] + d[i] * (start + end) / 2),
            "x",
            material,
            arm.materials[material].density,
            sections=(section,),
        )


def dot(a, b):
    return (a * b).sum(axis=-1, keepdims=True)


@dataclass(frozen=True)
class Arc:
    start: np.ndarray
    tangent: np.ndarray
    normal: np.ndarray
    turn: np.ndarray
    radius: np.ndarray

    def points(self, steps):
        a = self.turn[:, None, :] * np.linspace(0, 1, steps + 1)[None, :, None]
        return self.start[:, None, :] + self.radius[:, None, :] * (
            np.sin(a) * self.tangent[:, None, :]
            + (1 - np.cos(a)) * self.normal[:, None, :]
        )


def arc(a, v, b):
    c = b - a
    dist = np.sqrt(dot(c, c))
    unit = c / dist
    cos = np.clip(dot(v, unit), -1, 1)
    half = np.arccos(cos)
    sin = np.sin(half)
    if np.any(sin < 1e-8):
        raise SpecError("degenerate housing arc")
    return Arc(a, v, (unit - cos * v) / sin, 2 * half, dist / (2 * sin))


def biarc(a, v, b, w, ratio):
    """Join two arcs with a common tangent, splitting tangent distances by ratio."""
    c = b - a
    h = dot(c, v + ratio * w)
    d = dot(c, c) / (np.sqrt(h * h + 2 * ratio * dot(c, c) * (1 - dot(v, w))) + h)
    middle = (ratio * a + b + ratio * d * (v - w)) / (ratio + 1)
    return arc(a, v, middle), arc(b, -w, middle)


@dataclass(frozen=True)
class Loop:
    arcs: tuple[Arc, ...]

    @property
    def start(self):
        return self.arcs[0].start

    @property
    def end(self):
        return self.arcs[-1].start

    @property
    def outlet(self):
        return -self.arcs[-1].tangent

    @property
    def bends(self):
        return np.minimum.reduce([a.radius for a in self.arcs])[:, 0]

    @property
    def wrap(self):
        return sum(a.turn for a in self.arcs)[:, 0]

    @property
    def length(self):
        return sum(a.turn * a.radius for a in self.arcs)[:, 0]

    def paths(self, samples=97):
        parts = []
        for i, arc in enumerate(self.arcs):
            points = arc.points((samples - 1 + i) // 4)
            if i % 2:
                points = points[:, ::-1]
            parts.append(points[:, 1:] if i else points)
        return np.concatenate(parts, axis=1)


def loop(arm, pitch, side, *, jointed=False):
    face, _, axis = hand_tangents(arm) if jointed else tangents(arm)
    end = face - arm.tripod.socket * axis
    return _loop(
        arm.tripod,
        arm.bank.exit_radius,
        tuple(map(tuple, end)),
        tuple(map(tuple, axis)),
        pitch,
        side,
    )


@lru_cache(maxsize=32)
def _loop(t, inlet, seats_local, axis, pitch, side):
    """Slide a common waypoint outwards to take up a fixed length of sheath."""
    start = (
        np.column_stack((np.zeros(3), ports(t))) * inlet / t.radius
        - (t.guide + t.fan - t.flange) * X
    )
    rot = rotation(pitch, side)
    end = np.array(seats_local) @ rot.T
    u = np.array(axis) @ rot.T
    if np.any(np.linalg.norm(end - start, axis=1) >= t.housing):
        raise SpecError("Bowden housing cannot span sockets")
    clock = np.radians(t.loop_clock)
    outward = np.stack((np.zeros(3), np.sin(clock), np.cos(clock)), axis=1)
    chord = end - start - u * np.array(t.loop_lead)[:, None]
    direction = chord - dot(chord, outward) * outward
    direction /= np.sqrt(dot(direction, direction))
    # The waypoint slides in the nominated radial plane. Its tangent stays
    # perpendicular to that slide, biased toward the extrapolated outlet.
    centre = start + np.array(t.loop_bias)[:, None] * chord
    lo = np.zeros((3, 1))
    hi = lo + t.housing / 2
    inlet_axis = np.tile(X, (3, 1))
    ratio = np.asarray(t.loop_ratio)[:, None]
    for _ in range(23):
        bulge = (lo + hi) / 2
        waypoint = centre + outward * bulge
        path = Loop(
            (
                *biarc(start, inlet_axis, waypoint, direction, 1),
                *biarc(waypoint, direction, end, u, ratio),
            )
        )
        short = path.length[:, None] < t.housing
        lo, hi = np.where(short, bulge, lo), np.where(short, hi, bulge)
    if not np.allclose(path.length, t.housing, rtol=1e-6):
        raise SpecError("no constant-length Bowden path")
    return path


def routes(arm, pitch, side, samples=97):
    path = loop(arm, pitch, side)
    return path.paths(samples), path.bends
