"""Fixed saddle and tube with a rear spring hub and bearing-supported nose."""

import math
from dataclasses import replace

import numpy as np

from robot.arm import catalog
from robot.arm.solid import Solid, with_mass
from robot.arm.spec import SpecError
from robot.arm.split import bank
from robot.arm.turned import Form


def ends(arm):
    s = arm.split
    front = arm.tube.length - s.rear
    g = arm.compact
    width = catalog.load().inner_drive.bush[2]
    back = g.belt_x - width / 2 - 2 * g.plate - g.lash - arm.arm.roll_pack
    return back, front - s.head_space


def stiffness(arm):
    s = arm.split
    d, wall = s.shaft
    if not 0 < 2 * wall < d or s.shear_modulus <= 0:
        raise SpecError("invalid torque tube or shear modulus")
    start, end = ends(arm)
    if start >= end:
        raise SpecError("no shaft length")
    polar = math.pi / 32 * (d**4 - (d - 2 * wall) ** 4)
    return s.shear_modulus * polar / (end - start)


def ring(arm, name, x0, x1, outer, inner, material="aluminium", z=0):
    if not x1 > x0 or not outer > inner > 0:
        raise SpecError(f"invalid roll section {name}")
    return Solid(
        name,
        "tube",
        (outer, inner, x1 - x0),
        ((x0 + x1) / 2, 0, z),
        "x",
        material,
        arm.materials[material].density,
    )


def offset(part, height):
    """Rebase tube-frame extrusions and the stock tube in the elbow frame."""
    dz = height * bank.Z
    kw = {}
    if isinstance(part, Form):
        kw["sections"] = tuple(replace(s, origin=s.origin + dz) for s in part.sections)
    elif part.sheet:
        raise SpecError("expected axial stock or a section")
    return replace(
        part,
        at=tuple(part.at + dz),
        cross_holes=tuple((x, z + height, r) for x, z, r in part.cross_holes),
        **kw,
    )


def fixed(arm):
    s = arm.split
    r = arm.tube.outer / 2
    tube = ring(
        arm,
        "tube",
        -s.rear,
        arm.tube.length - s.rear,
        r,
        r - arm.tube.wall,
        arm.tube.material,
        s.height,
    )
    yield replace(tube, opacity=arm.links["forearm"].opacity)
    from robot.arm.split import passive

    for p in passive.fixed(arm):
        yield offset(p, s.height)
    b = catalog.load().bearings[s.bearing]
    if (
        b.bore != s.shaft[0]
        or s.bearing_pitch <= b.width
        or not 0 < s.head_space < s.nose_depth
    ):
        raise SpecError("check torque shaft and bearing lands")
    front = arm.tube.length - s.rear - s.nose_depth - arm.tripod.running - b.width
    for name, x in (
        ("tail", -s.rear),
        ("inner", front - s.bearing_pitch),
        ("outer", front),
    ):
        yield ring(
            arm,
            name + "_seat",
            x,
            x + b.width,
            r - arm.tube.wall,
            b.outer / 2,
            z=s.height,
        )
        race = ring(
            arm,
            name + "_bearing",
            x,
            x + b.width,
            b.outer / 2,
            b.bore / 2,
            "steel",
            s.height,
        )
        yield with_mass(race, b.mass)


def rotor(arm):
    s, g = arm.split, arm.compact
    r = arm.tube.outer / 2
    d, wall = s.shaft
    start, end = ends(arm)
    face = arm.tube.length - s.rear
    tail = g.belt_x + catalog.load().inner_drive.bush[2] / 2 + g.lash + g.collar[1]
    if tail + arm.tripod.running >= -s.rear:
        raise SpecError("roll thrust collar interferes with fixed tube")
    yield ring(arm, "torque_tube", start, end, d / 2, d / 2 - wall)
    # Bond the spring cage to a short hub matching the original liner OD datum.
    yield ring(arm, "spring_hub", start, tail, r, d / 2, "petg")
    # Recess the three existing screw heads behind the wrist seat.
    rim = r - arm.tube.wall - arm.tripod.clearance
    yield ring(arm, "nose_hub", face - s.nose_depth, end, rim, d / 2)
    yield ring(arm, "nose_lip", end, face, rim, rim - s.backing)


def series(arm):
    j = arm.joints[arm.index["forearm_roll"]]
    spring = arm.arm.series_stiffness * j.ratio**2
    return 1 / (1 / spring + 1 / stiffness(arm))


class Spans:
    """Six free spans across roll in wrist ABC, thumb, pair, splay order."""

    def __init__(self, arm):
        from robot.arm.split import wrist

        fixed, moving = np.stack([p[2:4] for p in wrist.leads(arm)]).transpose(1, 0, 2)
        if arm.integrated:
            fixed[:, 0] += arm.trio.bank_shift / 1000
        self.square = np.sum((moving - fixed) ** 2, axis=1)
        self.rest = np.sqrt(self.square)
        self.dot = np.sum(fixed[:, 1:] * moving[:, 1:], axis=1)
        self.cross = fixed[:, 1] * moving[:, 2] - fixed[:, 2] * moving[:, 1]

    def at(self, roll):
        """Extra payout (m) and resisting moment arm dL/droll (m/rad)."""
        c, s = math.cos(roll), math.sin(roll)
        length = np.sqrt(self.square + 2 * ((1 - c) * self.dot + s * self.cross))
        return length - self.rest, (s * self.dot + c * self.cross) / length
