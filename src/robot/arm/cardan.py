"""Stock D-shafts and #1999 hubs. The internal Cardan is a fit envelope only."""

import math

import numpy as np

from robot.arm import catalog, claw, wrist_joint
from robot.arm.router import X, Y, Z, cylinder
from robot.arm.sheet import Hole, Placed, Sheet
from robot.arm.solid import Solid, with_mass
from robot.arm.spec import SpecError
from robot.arm.turned import Form, Section


def holes(moving, all_six=False):
    """The two radial screws share a generator halfway between flange holes."""
    stock = catalog.load()
    phase = 0 if not moving else math.pi / 6
    return tuple(
        Hole(
            (stock.cardan.pitch * math.sin(a), stock.cardan.pitch * math.cos(a)),
            stock.bolts["m3"].clearance,
        )
        for i in range(0, 6, 1 if all_six else 2)
        for a in (phase + i * math.pi / 3,)
    )


def engagement(t, moving):
    c = catalog.load().cardan
    stop = t.anchor + t.plate if moving else t.guide + t.fan - t.flange
    return c.length / 2 + c.lengths[moving] - stop


def shaft(arm, moving, origin):
    """Seat the two unmodified shaft ends against solid laser-cut faces."""
    t = arm.tripod
    stock = catalog.load()
    c = stock.cardan
    sign = 1 if moving else -1
    direction = -sign * X
    flat = Z if moving else Y
    flange = t.anchor if moving else t.guide + t.fan - t.flange
    h = t.plate + t.backing if moving else t.flange
    seat = origin + sign * flange * X
    stop = seat - (t.plate * direction if moving else 0)
    fit = engagement(t, moving)
    if (
        not math.isclose(fit, c.socket_depth, abs_tol=1e-9)
        or fit < c.setback + stock.bolts["m4"].diameter / 2
    ):
        raise SpecError(
            "stock shaft must bottom in coupling and cover entire set screw"
        )
    if flange < c.length / 2 + c.hub_height + t.clearance:
        raise SpecError("hub too close to coupling")
    radius = c.diameter / 2
    land = radius - c.flat_depth
    length = c.lengths[moving]
    shaft = Form(
        "wrist_d_shaft",
        "cylinder",
        (radius, length, 0),
        tuple(stop + direction * length / 2),
        "x",
        "steel",
        0,
        sections=(
            cylinder("new", stop, Y, direction, radius, 0, length),
            Section(
                "cut",
                stop + flat * land,
                direction,
                np.cross(flat, direction),
                ((0, -radius), (length, -radius), (length, radius), (0, radius)),
                radius,
            ),
        ),
    )
    yield with_mass(shaft, c.masses[moving])
    bolt = stock.bolts["m3"]
    hub = [
        cylinder("new", seat, Y, direction, c.hub_od / 2, 0, c.flange),
        cylinder("join", seat, Y, direction, c.boss_od / 2, c.flange, c.hub_height),
        cylinder("cut", seat, Y, direction, radius + t.running / 4, 0, c.hub_height),
    ]
    for hole in holes(moving, True):
        hub.append(
            cylinder(
                "cut",
                seat + [0, *hole.at],
                Y,
                direction,
                bolt.diameter / 2 + t.running / 4,
                0,
                c.flange,
            )
        )
    hardware = []
    for i, (height, depth) in enumerate(
        zip((c.flange / 2, (c.flange + c.hub_height) / 2), c.hub_screws, strict=True)
    ):
        at = seat + direction * height
        hub.append(
            cylinder(
                "cut", at, X, flat, bolt.diameter / 2 + t.running / 4, 0, c.hub_od / 2
            )
        )
        hardware.append(
            Solid(
                f"wrist_hub_set{i}",
                "cylinder",
                (bolt.diameter / 2, depth, 0),
                tuple(at + flat * (land + depth / 2)),
                "z" if moving else "y",
                "steel",
                arm.materials["steel"].density,
            )
        )
    yield from hardware
    body = Form(
        "wrist_hub",
        "box",
        (c.hub_height, c.hub_od, c.hub_od),
        tuple(seat + direction * c.hub_height / 2),
        "x",
        "aluminium",
        0,
        sections=tuple(hub),
    )
    yield with_mass(body, c.hub_mass)
    if moving:
        disk = Sheet(
            "thrust_disk",
            "",
            t.backing,
            arm.materials["aluminium"].density,
            disc=c.hub_od,
            holes=holes(True),
        )
        yield claw._profile(
            "thrust_disk", Placed(disk, "YZ", t.anchor + t.plate), "aluminium"
        )
    grip = catalog.pick(bolt.lengths, h + bolt.diameter)
    if grip - h > c.flange + t.running:
        raise SpecError("flange screw exits hub")
    for i, hole in enumerate(holes(moving)):
        yield from wrist_joint.screw(
            bolt, f"wrist_hub{i}", (seat[0] + sign * h, *hole.at), grip, -sign
        )
    # A visible keep-out with budgeted mass, no implied reader attachment.
    size = t.reader_reserve
    centre = (
        origin
        + sign * X * (c.length / 2 + size[0] / 2)
        - Y * (c.hub_od / 2 + size[1] / 2 + t.clearance)
    )
    if moving and t.wide:
        centre += t.wide.reader_offset
    yield with_mass(
        Solid("wrist_reader_reserve", "box", size, tuple(centre), "x", "pcb", 0),
        t.reader_mass,
    )


def half(arm, moving, origin):
    """Assumed yoke and blind socket, aligned with the D-shaft flat at neutral."""
    c = catalog.load().cardan
    t = arm.tripod
    axis = Z if moving else Y
    d = X if moving else -X
    radial = np.cross(axis, d)
    outer = c.length / 2
    shoulder = outer - c.socket_depth - t.clearance
    land = c.diameter / 2 - c.flat_depth
    screw = outer - c.setback
    bolt = catalog.load().bolts["m4"]
    sections = [cylinder("new", origin, Y, d, c.outer / 2, shoulder, outer)]
    for sign in (-1, 1):
        h = c.lug_radius
        sections.append(
            Section(
                "join",
                origin + axis * sign * c.lug_inner,
                d,
                sign * radial,
                (
                    (0, -h),
                    (shoulder + t.clearance, -h),
                    (shoulder + t.clearance, h),
                    (0, h),
                ),
                c.lug_outer - c.lug_inner,
                ((3, (0, 0), math.pi),),
            )
        )
    sections.extend(
        (
            cylinder("cut", origin, X, axis, c.pin / 2 + t.running, -c.outer, c.outer),
            cylinder(
                "cut",
                origin,
                Y,
                d,
                c.diameter / 2 + t.running / 4,
                outer - c.socket_depth,
                outer,
            ),
            cylinder(
                "cut",
                origin + screw * d,
                X,
                axis,
                bolt.diameter / 2 + t.running / 4,
                0,
                c.outer,
            ),
        )
    )
    body = Form(
        "wrist_yoke",
        "box",
        (outer + h, c.outer, c.outer),
        tuple(origin + d * (outer - h) / 2),
        "x",
        "steel",
        0,
        sections=tuple(sections),
    )
    fastener = Solid(
        "wrist_joint_set",
        "cylinder",
        (bolt.diameter / 2, c.set_length, 0),
        tuple(origin + d * screw + axis * (land + c.set_length / 2)),
        "z" if moving else "y",
        "steel",
        arm.materials["steel"].density,
    )
    return body, fastener


def install(arm, fore, palm):
    c = catalog.load().cardan
    density = arm.materials["steel"].density
    carrier = [
        Solid("cardan_block", "box", (c.knuckle,) * 3, (0, 0, 0), "x", "steel", density)
    ]
    for axis, unit in (("y", Y), ("z", Z)):
        for sign in (-1, 1):
            length = c.lug_outer - c.knuckle / 2
            carrier.append(
                Solid(
                    f"journal_{axis}{sign}",
                    "cylinder",
                    (c.pin / 2, length, 0),
                    tuple(unit * sign * (c.lug_outer - length / 2)),
                    axis,
                    "steel",
                    density,
                )
            )
    budget = (c.mass - sum(s.mass for s in carrier)) / 2
    for moving, body in enumerate((fore, palm)):
        origin = np.zeros(3) if moving else arm.links["forearm"].length * X
        body.extend(shaft(arm, moving, origin))
        yoke, screw = half(arm, moving, origin)
        body.extend((with_mass(yoke, budget - screw.mass), screw))
    return carrier
