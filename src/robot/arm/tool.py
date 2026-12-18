"""Mechanical contract at the moving plate. All tools approach along -X."""

from itertools import product

from robot.arm import bowden, catalog, claw, wrist_joint
from robot.arm.sheet import Hole, Placed, Sheet
from robot.arm.solid import Solid, with_mass
from robot.arm.spec import SpecError

# Order of bowden.ports, positive Y, negative Y, bottom.
PORTS = (2, 6, 4)


def parked(arm):
    """Output leads straight ahead for an unloaded change, one metal stop each."""
    t = arm.tripod
    d, length = t.nipple
    if not arm.tendon.line < d < t.link_od or not 0 < length < min(
        t.pigtail, t.link_length
    ):
        raise SpecError("cable stop does not fit release")
    for station, (y, z) in zip(PORTS, bowden.ports(t), strict=True):
        x = t.anchor + t.plate + t.socket
        lead = Solid(
            f"port{station}_cord",
            "cylinder",
            (arm.tendon.line / 2, t.pigtail, 0),
            (x + t.pigtail / 2, y, z),
            "x",
            "urethane",
            0,
        )
        yield with_mass(lead, t.wire_density * t.pigtail)
        yield Solid(
            f"port{station}_stop",
            "tube",
            (d / 2, arm.tendon.line / 2, length),
            (x + t.pigtail - length / 2, y, z),
            "x",
            "steel",
            arm.materials["steel"].density,
        )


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
    b = catalog.load().bearings["625"]
    alu = arm.materials["aluminium"].density
    r = t.cross / 2
    x = t.anchor + t.plate
    w = r + t.web
    fork = Sheet(
        "wrist_rib",
        "",
        t.web,
        alu,
        outline=(
            (-r, -r),
            (r, -r),
            (t.anchor - t.neck, -t.waist),
            (t.anchor, -w),
            *wrist_joint.tongue(t, t.anchor, -t.waist, -1, t.plate),
            *wrist_joint.slot(t, t.anchor, 0, -1),
            *wrist_joint.tongue(t, t.anchor, t.waist, -1, t.plate),
            (t.anchor, w),
            (t.anchor - t.neck, t.waist),
            (r, r),
            (-r, r),
        ),
        corners=(r, *([0] * 22), r),
        holes=(
            Hole((0, 0), b.bore + 2 * t.running),
            Hole((t.cross, 0), t.web_eye),
        ),
    )
    for sign in (-1, 1):
        z = sign * (r + t.clearance + t.web / 2)
        yield claw._profile(
            f"wrist_rib{sign}", Placed(fork, "XY", z - t.web / 2), "aluminium"
        )
        yield from wrist_joint.clamp(arm, f"rib{sign}", (x, 0, z), -1, t.plate)
    bolt = catalog.load().bolts["m3"]
    y, z = pattern(t)[-1].at
    yield from wrist_joint.screw(bolt, "register", (t.anchor, y, z), key_length(t), 1)
    yield wrist_joint.nut(arm, bolt, "register_nut", (x, y, z), 1)
    board = Solid(
        "power_can", "box", t.mcu, (x + t.mcu[0] / 2, 0, board_height(t)), "x", "pcb", 0
    )
    yield with_mass(board, t.mcu_mass)


def board_height(t):
    return (
        t.cross + t.web + t.mcu[2] + catalog.load().bolts["m2"].head[0]
    ) / 2 + 2 * t.clearance


def key_length(t):
    return catalog.pick(
        catalog.load().bolts["m3"].lengths, t.plate + t.stand + t.key_projection
    )


def mount_length(t):
    bolt = catalog.load().bolts["m3"]
    return catalog.pick(
        bolt.lengths, t.adapter + t.stand + t.plate + bolt.nut[1] + bolt.pitch
    )


def fasteners(arm):
    t = arm.tripod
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
