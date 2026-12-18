"""Tube-end cartridge. Axial inlets alternate between sheaves and housing stops."""

import math

import numpy as np

from robot.arm.solid import Solid, with_mass
from robot.arm.spec import SpecError
from robot.arm.turned import Form, Section

X, Y, Z = np.eye(3)


def cylinder(mode, origin, radial, axis, radius, lo, hi):
    return Section(
        mode, origin, radial, axis, ((0, lo), (radius, lo), (radius, hi), (0, hi))
    )


def rectangle(origin, u, v, a, b, c, d, depth):
    return Section("join", origin, u, v, ((a, c), (b, c), (b, d), (a, d)), depth)


def wheel(arm, i, centre, n):
    t = arm.tripod
    half = t.pulley_width / 2
    root = t.cord_bend - arm.tendon.line / 2
    groove = arm.tendon.line / 2 + t.running
    rim = t.cord_bend + t.pulley_lip
    bore = t.pulley_pin / 2 + t.running
    if not bore < root or groove >= half or rim <= root + groove:
        raise SpecError("invalid idler groove")
    section = Section(
        "new",
        centre,
        X,
        n,
        (
            (bore, -half),
            (rim, -half),
            (rim, -groove),
            (root + groove, -groove),
            (root + groove, groove),
            (rim, groove),
            (rim, half),
            (bore, half),
        ),
        arcs=((3, (root + groove, 0), -math.pi),),
    )
    yield Form(
        f"wrist_wheel{i}",
        "box",
        (2 * rim,) * 3,
        tuple(centre),
        "x",
        "petg",
        arm.materials["petg"].density,
        printed=True,
        sections=(section,),
    )
    end = half + 2 * t.running + t.pulley_wall
    pin = cylinder("new", centre, X, n, t.pulley_pin / 2, -end, end)
    yield Form(
        f"wrist_axle{i}",
        "box",
        (2 * end,) * 3,
        tuple(centre),
        "x",
        "steel",
        arm.materials["steel"].density,
        sections=(pin,),
    )


def cartridge(arm, eyes, ports):
    t = arm.tripod
    x = arm.links["forearm"].length - t.guide - t.fan
    base = x * X
    outer = arm.tube.outer / 2
    pilot = outer - arm.tube.wall - t.running
    feed = arm.bank.exit_radius
    if (
        feed + t.housing_od / 2 + t.running >= pilot
        or t.ferrule_depth > t.flange
        or t.line_bore <= arm.tendon.line
    ):
        raise SpecError("invalid cartridge seat")
    # Lugs seat in closed through-windows in the two fork ears. Assemble
    # the ears around the piloted plug before tightening the tube clamp.
    length, engage, height = t.lug
    steps = [
        cylinder("new", base, Y, X, outer, 0, t.flange),
        cylinder("join", base, Y, X, pilot, -t.pilot, 0),
        cylinder("cut", base, Y, X, feed - t.pin_land, -t.pilot, t.flange),
    ]
    for sign in (-1, 1):
        steps.append(
            rectangle(
                base - Z * height / 2,
                X,
                Y,
                0,
                length,
                sign * (outer - t.web),
                sign * (outer + engage),
                height,
            )
        )
    for i, (y, z) in enumerate(eyes + ports):
        r = np.array([0, y, z]) / t.radius
        n = np.cross(X, r)
        port = base + feed * r
        steps.append(cylinder("cut", port, r, X, t.line_bore / 2, -t.pilot, t.flange))
        if i >= 3:
            steps.append(
                cylinder(
                    "cut",
                    port,
                    r,
                    X,
                    t.housing_od / 2 + t.running,
                    t.flange - t.ferrule_depth,
                    t.flange,
                )
            )
        else:
            centre = port + t.pulley_offset * X + t.cord_bend * r
            inside = t.pulley_width / 2 + 2 * t.running
            for side in (-inside - t.pulley_wall, inside):
                steps.append(
                    rectangle(
                        base + n * side,
                        X,
                        r,
                        t.flange,
                        t.pulley_offset + t.pin_land,
                        feed,
                        feed + t.cord_bend + t.pin_land,
                        t.pulley_wall,
                    )
                )
            end = inside + t.pulley_wall
            steps.append(cylinder("cut", centre, X, n, t.pulley_pin / 2, -end, end))
            yield from wheel(arm, i, centre, n)
        length = x + arm.bank.setback - t.pilot
        cord = Solid(
            f"wrist_cord{i}",
            "cylinder",
            (arm.tendon.line / 2, length, 0),
            tuple(port - X * (t.pilot + length / 2)),
            "x",
            "urethane",
            0,
        )
        yield with_mass(cord, t.wire_density * length)
    plug = Form(
        "wrist_cartridge",
        "box",
        (t.pulley_offset, 2 * outer, 2 * outer),
        tuple(base + X * t.flange / 2),
        "x",
        "petg",
        arm.materials["petg"].density,
        printed=True,
        sections=tuple(steps),
    )
    # Fixed-side allowance for the flexible housing, including its ferrule.
    yield with_mass(
        plug, plug.mass + 3 * (t.housing / 2 + t.ferrule_depth) * t.housing_density
    )
