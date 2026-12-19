"""Mechanical contract at the moving plate. All tools approach along -X."""

from dataclasses import replace
from itertools import product

from robot.arm import bowden, catalog, wrist_joint
from robot.arm.sheet import Hole, Sheet
from robot.arm.solid import Solid, with_mass
from robot.arm.spec import SpecError

# Order of bowden.ports, positive Y, negative Y, bottom.
PORTS = (2, 6, 4)


def parked(arm):
    """Output leads on their tangents for an unloaded change, one metal stop each."""
    t = arm.tripod
    d, length = t.nipple
    if not arm.tendon.line < d < t.link_od or not 0 < length < min(
        t.pigtail, t.link_length
    ):
        raise SpecError("cable stop does not fit release")
    for i, station in enumerate(PORTS):
        yield from bowden.parked(arm, i, station)


def face(t):
    return t.anchor + t.plate + t.stand


def pattern(t):
    half = t.pattern / 2
    bolt = catalog.load().bolts["m3"]
    return tuple(
        Hole(at, bolt.clearance) for at in product((-half, half), repeat=2)
    ) + (Hole((0, -half), bolt.diameter + 2 * t.running),)


def blank(arm):
    """Generic mating coupon with a keyed mounting pattern, independent of digits."""
    t = arm.tripod
    b = t.pattern / 2 + t.waist
    return Sheet(
        "blank",
        "",
        t.adapter,
        arm.materials["aluminium"].density,
        outline=((-b, -b), (b, -b), (b, b), (-b, b)),
        corners=t.waist,
        holes=pattern(t),
    )


def receiver(arm):
    t = arm.tripod
    x = t.anchor + t.plate
    bolt = catalog.load().bolts["m3"]
    y, z = pattern(t)[-1].at
    yield from wrist_joint.screw(bolt, "register", (t.anchor, y, z), key_length(t), 1)
    yield wrist_joint.nut(arm, bolt, "register_nut", (x, y, z), 1)
    board = Solid(
        "power_can", "box", t.mcu, (x + t.mcu[0] / 2, 0, board_height(t)), "x", "pcb", 0
    )
    yield with_mass(board, t.mcu_mass)


def board_height(t):
    return (catalog.load().cardan.hub_od + t.mcu[2]) / 2 + t.clearance


def key_length(t):
    return catalog.pick(
        catalog.load().bolts["m3"].lengths, t.plate + t.stand + t.key_projection
    )


def mount_length(t):
    bolt = catalog.load().bolts["m3"]
    return catalog.pick(
        bolt.lengths, t.adapter + t.stand + t.plate + bolt.nut[1] + bolt.pitch
    )


def fasteners(arm, thickness=None):
    t = arm.tripod
    if thickness is not None:
        t = replace(t, adapter=thickness)
    bolt = catalog.load().bolts["m3"]
    spacer = catalog.load().spacers["m3"]
    if t.stand not in spacer.lengths or spacer.bore <= bolt.diameter:
        raise SpecError("no matching plain M3 spacer")
    for i, h in enumerate(pattern(t)[:-1]):
        y, z = h.at
        yield from wrist_joint.screw(
            bolt, f"mount{i}", (face(t) + t.adapter, y, z), mount_length(t), -1
        )
        yield wrist_joint.nut(arm, bolt, f"mount{i}_nut", (t.anchor, y, z), -1)
        yield Solid(
            f"mount{i}_spacer",
            "tube",
            (spacer.outer / 2, spacer.bore / 2, t.stand),
            (face(t) - t.stand / 2, y, z),
            "x",
            spacer.material,
            arm.materials[spacer.material].density,
        )
