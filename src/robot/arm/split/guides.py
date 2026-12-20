"""Split wrist guide plate, turned liners and axially sliding printed wheels."""

import math

import numpy as np

from robot.arm import catalog, router, routing, wrist_joint
from robot.arm.spec import SpecError
from robot.arm.split import bank, pulley
from robot.arm.turned import Section

X, Y, Z = np.eye(3)


def supports(arm, frames):
    t, s, w = arm.tripod, arm.split, arm.wide_wrist
    pivot = arm.links["forearm"].length
    cap = pivot - t.guide - t.fan + t.flange
    face = pivot + s.top[0]
    wall = t.web
    rear = face - wall
    if rear <= cap or s.lower[0] != s.top[0]:
        raise SpecError("need a common wrist plate ahead of cap")
    pad = t.brace_pad
    bolt = catalog.load().bolts["m3"]
    length = catalog.pick(
        bolt.lengths, face - cap + pad + t.ferrule_depth + bolt.nut[1] + bolt.pitch
    )
    inner = t.brace_radius - pad
    outer = t.brace_radius + pad + wall
    plate = [
        Section(
            "new",
            rear * X,
            Y,
            X,
            ((inner, 0), (outer, 0), (outer, wall), (inner, wall)),
        )
    ]
    r = t.cord_bend - arm.tendon.line / 2
    bore = t.line_bore / 2
    neck = bore + w.shell
    angle = math.radians(w.flare)
    deep = r * math.sin(angle)
    lip = bore + r * (1 - math.cos(angle))
    neutral = pulley.route(arm, 0, 0)
    half, inside, outside = s.bars
    for i, (radial, tangent, pair) in enumerate(frames):
        # One annular plate with three radial tabs, clearing the alternating housings.
        width = t.brace_pitch / 2 + pad + wall
        if i:
            side = Y if i == 1 else -Y
            plate.append(
                router.rectangle(
                    rear * X,
                    side,
                    Z if i == 1 else -Z,
                    inner,
                    outside + wall,
                    -width if i == 1 else -pad,
                    pad if i == 1 else width,
                    wall,
                )
            )
        else:
            plate.append(
                router.rectangle(
                    rear * X,
                    radial,
                    tangent,
                    t.brace_radius,
                    outer + wall,
                    -width,
                    width,
                    wall,
                )
            )
        at = np.array([face, *routing.outlets(arm)[i]])
        plate.append(
            router.cylinder("cut", at, Y, X, neck + t.running, -2 * wall, wall)
        )
        for j, hole in enumerate(pair):
            name = f"wrist_station{i}_{j}"
            pos = np.array([face, *hole.at])
            plate.append(
                router.cylinder("cut", pos, Y, X, hole.diameter / 2, -2 * wall, wall)
            )
            yield bank.rod(
                arm,
                name + "_spacer",
                pos - (face - cap) * X,
                pos - wall * X,
                pad,
                "aluminium",
                bore=hole.diameter / 2,
            )
            yield from wrist_joint.screw(bolt, name, pos, length, -1)
            yield wrist_joint.nut(
                arm,
                bolt,
                name + "_nut",
                pos - (face - cap + t.ferrule_depth + pad) * X,
                -1,
            )
        liner = Section(
            "new",
            at,
            Y,
            X,
            (
                (bore, -wall),
                (bore, 0),
                (lip, deep),
                (lip + w.shell, deep),
                (lip + w.shell, 0),
                (neck, 0),
                (neck, -wall),
            ),
            arcs=((1, (bore + r, 0), -angle),),
        )
        yield bank.form(arm, f"wrist_flare{i}", [liner], "aluminium")
        centre = neutral.centre[i] + pivot * X
        x, _, z = centre
        lo, hi = ((-half, half), (inside, outside), (-outside, -inside))[i]
        pin = s.axle / 2
        yield bank.rod(arm, f"wrist_axle{i}", (x, lo, z), (x, hi, z), pin)
        if i:
            sign = 1 if i == 1 else -1
            yield bank.rod(
                arm,
                f"wrist_stop{i}",
                (x, sign * inside, z),
                (x, sign * (inside + wall), z),
                pin + wall,
                bore=pin,
            )
        # Cheeks land on the plate. Lower pins are cantilevered inward.
        for sign in (-1, 1) if not i else ((1,) if i == 1 else (-1,)):
            side = hi - wall if sign > 0 else lo
            level = t.brace_radius if not i else z - wall
            tip = pin + wall
            cheek = Section(
                "new",
                (0, side, 0),
                Z,
                X,
                ((level - pad, face), (level + pad, face), (z + tip, x), (z - tip, x)),
                wall,
                arcs=((2, (z, x), math.pi),),
            )
            hole = router.cylinder("cut", (x, side, z), Z, Y, pin, -wall, 2 * wall)
            yield bank.form(arm, f"wrist_bracket{i}_{sign}", [cheek, hole], "aluminium")
        # 90 degree V. Its bisector seats the line centre sqrt(2) radii above the root.
        root = s.sheave - arm.tendon.line / math.sqrt(2)
        rim = s.sheave + s.wheel_lip
        groove = rim - root
        hub = pin + t.running
        b = s.wheel_width / 2
        if not hub < root or not 0 < groove < b:
            raise SpecError("invalid sliding sheave")
        wheel = Section(
            "new",
            centre,
            X,
            Y,
            (
                (hub, -b),
                (rim, -b),
                (rim, -groove),
                (root, 0),
                (rim, groove),
                (rim, b),
                (hub, b),
            ),
        )
        yield bank.form(arm, f"wrist_wheel{i}", [wheel])
    yield bank.form(arm, "wrist_guide_plate", plate, "aluminium")
