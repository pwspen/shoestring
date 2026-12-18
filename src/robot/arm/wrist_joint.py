"""Through screws and edge-on nut slots in the six-line wrist's cut sheets."""

import math

from robot.arm import catalog, claw
from robot.arm.sheet import Hole, Placed, Sheet
from robot.arm.solid import Solid, with_mass
from robot.arm.spec import SpecError


def screw(bolt, name, at, length, direction):
    """At the bearing face of the head, shank pointing along ±X."""
    x, y, z = at
    for part, start, diameter, height, mass in (
        ("head", -bolt.head[1], *bolt.head, bolt.head_mass),
        ("shank", 0, bolt.diameter, length, length * bolt.mass_per_metre),
    ):
        centre = (x + direction * (start + height / 2), y, z)
        solid = Solid(
            f"{name}_{part}",
            "cylinder",
            (diameter / 2, height, 0),
            centre,
            "x",
            "steel",
            0,
        )
        yield with_mass(solid, mass)


def nut(arm, bolt, name, at, direction, *, vertical=False):
    """Hex flats against slot walls. The nut bears on the face at 'at'."""
    x, y, z = at
    flats, height = bolt.nut
    r = flats / math.sqrt(3)
    angles = [i * math.pi / 3 + (0 if vertical else math.pi / 6) for i in range(6)]
    part = Sheet(
        name,
        "",
        height,
        arm.materials["steel"].density,
        outline=tuple((r * math.cos(a), r * math.sin(a)) for a in angles),
        holes=(Hole((0, 0), bolt.diameter),),
    )
    return claw._profile(
        name, Placed(part, "YZ", min(x, x + direction * height), (y, z)), "steel"
    )


def slot(t, edge, centre, direction):
    """Open T cut in outline order from low to high across the rib end."""
    bolt = catalog.load().bolts["m2"]
    throat = bolt.clearance / 2
    width = bolt.nut[0] / 2 + t.running
    land = edge + direction * t.nut_land
    back = edge + direction * t.nut_depth
    if width * 2 >= bolt.nut[0] * 2 / math.sqrt(3):
        raise SpecError("nut can rotate in slot")
    return (
        (edge, centre - throat),
        (land, centre - throat),
        (land, centre - width),
        (back, centre - width),
        (back, centre + width),
        (land, centre + width),
        (land, centre + throat),
        (edge, centre + throat),
    )


def tongue(t, edge, centre, direction, thickness):
    a, b = centre - t.tab / 2, centre + t.tab / 2
    end = edge - direction * (thickness - t.running)
    return ((edge, a), (end, a), (end, b), (edge, b))


def clamp(arm, name, at, direction, thickness, *, vertical=False):
    """M2 screw through the plate, nut dropped into the perpendicular rib."""
    t = arm.tripod
    bolt = catalog.load().bolts["m2"]
    grip = thickness + t.nut_land
    length = catalog.pick(bolt.lengths, grip + bolt.nut[1] + bolt.pitch)
    if length - thickness >= t.nut_depth:
        raise SpecError("screw bottoms in nut pocket")
    x, y, z = at
    yield from screw(bolt, name, at, length, direction)
    yield nut(
        arm,
        bolt,
        name + "_nut",
        (x + direction * grip, y, z),
        direction,
        vertical=vertical,
    )
