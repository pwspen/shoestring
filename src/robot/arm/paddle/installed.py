"""Trio's two rigid hinges. All distances in metres, positive angles open."""

from math import cos, degrees, sin

import numpy as np

from robot.arm import mesh
from robot.arm.paddle import geometry
from robot.arm.paddle.model import Y, turn
from robot.arm.solid import Hinge
from robot.arm.vision.install import properties

AXES = ("thumb", "pair")


def limits(arm):
    fin = arm.ribbed
    return degrees(fin.pinch), degrees(fin.s.hi)


def tip(arm, lane=0):
    """Material point tangent to the pinch plane on each rounded nose."""
    fin = arm.ribbed
    r = fin.r.rounding
    x = fin.tip - r - r * sin(fin.pinch)
    y = fin.face + r - r * cos(fin.pinch)
    return (x, -y if lane else y, lane * arm.fingers.lane)


def pinch_point(arm):
    fin = arm.ribbed
    return np.array([fin.s.pin, arm.fingers.offset, 0]) + turn(fin.pinch) @ tip(arm)


def reliefs(arm, parts):
    for part in parts:
        if part.name.endswith("_root_socket"):
            yield part.geometry
        elif part.name.startswith("knot"):
            lo, hi = np.array(mesh._solid(part).bounding_box()).reshape(2, 3)
            yield geometry.box((hi + lo) / 2, hi - lo + 2 * arm.tripod.clearance)


def solids(arm, cutouts):
    """Separate the fixed return envelopes from the moving saddles."""
    fin = arm.ribbed
    s = fin.s
    for key, shape, color in fin.parts(0, returns=False):
        body = "hand"
        material = "petg"
        if key == "frame":
            for cutout in cutouts:
                shape -= cutout
        elif key == "palm":
            material = "tpu"
        elif key.endswith("axle"):
            material = "steel"
        else:
            side = 1 if key.startswith("thumb") else -1
            body = "thumb" if side == 1 else "pair"
            shape = shape.translate((-s.pin, -side * s.f.offset, 0))
            if key.endswith("TPU"):
                material = "tpu"
            elif not key.endswith("drum"):
                material = "tendon"
        yield body, key, shape, material, color
    yield from returns(s, s.hi)


def returns(s, opening):
    """Newton keeps the unloaded envelope. CAD shows the wrap at first contact."""
    for i, name in enumerate(AXES):
        band = geometry.strap(s, opening, i, trim=True).translate(
            (s.pin, s.f.offset, 0)
        )
        yield "hand", name + " return", band.mirror(Y) if i else band, "tpu", "169ba7"


def fit(arm, bodies, hinges):
    from robot.arm.integrated import Component

    s = arm.ribbed.s
    cutouts = list(reliefs(arm, bodies["hand"]))
    for name, side in zip(AXES, (1, -1), strict=True):
        bodies[name] = []
        hinges.append(
            Hinge(
                name,
                "hand",
                name,
                (0, 0, side),
                (s.pin, side * s.f.offset, 0),
                range=limits(arm),
                driven=True,
            )
        )
    for body, key, shape, material, color in solids(arm, cutouts):
        rho = arm.materials[material].density
        props = properties(shape)
        surface = mesh.colored_surface(key, color, shape)
        bodies[body].append(
            Component(
                key,
                tuple(props.center_mass),
                float(rho * props.volume),
                rho * props.inertia,
                surface,
            )
        )
