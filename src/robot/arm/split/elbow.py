"""Paired trunnions and load-spreading stops. Faces parallel at bottom-out."""

import math
from dataclasses import replace

import numpy as np

from robot.arm import catalog, hubs, router
from robot.arm.sheet import Placed, Sheet
from robot.arm.solid import Solid
from robot.arm.spec import SpecError
from robot.arm.split import bank
from robot.arm.split.bank import X, Y, Z, block, form


def faces(arm, closed):
    """Moving face centre and local tangent in elbow coordinates at zero flex."""
    s = arm.split
    radius, length, width = s.closed_face if closed else s.open_face
    angle = math.radians(s.range[int(closed)])
    u = X * math.cos(angle) + Z * math.sin(angle)
    n = np.cross(u, Y)
    residual = arm.stops.pad * (1 - arm.stops.compression)
    point = (
        radius * X + Z * (s.height - s.landing)
        if closed
        else -radius * u + (s.open_height + residual) * n
    )
    # Project the mating plane back into the fixed upper-arm frame.
    fixed = X * (arm.links["upper_arm"].length + point @ u) + Z * (point @ n)
    return point, u, fixed, length, width


def landing(arm, closed):
    s = arm.split
    _, _, fixed, length, width = faces(arm, closed)
    sign = -1 if closed else 1
    pad = arm.stops.pad
    base = fixed - sign * Z * pad * (1 - arm.stops.compression)
    depth = abs(base[2]) - arm.tube.outer / 2
    if depth <= 0:
        raise ValueError("landing intersects upper tube")
    side = "closed" if closed else "open"
    depth += s.backing
    saddle = block(base - sign * Z * depth / 2, X, Y, (length, width, depth))
    seat = router.cylinder("cut", base * X, Y, X, arm.tube.outer / 2, -length, length)
    yield form(arm, side + "_pedestal", [saddle, seat], "aluminium")
    # Two metal rails flank the replaceable elastomer and set its crush limit.
    for i in (-1, 1):
        h = pad * (1 - arm.stops.compression)
        yield form(
            arm,
            side + f"_stop{i}",
            [
                block(
                    base + sign * Z * h / 2 + i * Y * (width - s.backing) / 2,
                    X,
                    Y,
                    (length, s.backing, h),
                )
            ],
            "aluminium",
        )
    yield form(
        arm,
        side + "_bumper",
        [block(base + sign * Z * pad / 2, X, Y, (length, width - 2 * s.backing, pad))],
        "tpu",
    )


def strike(arm, closed):
    s = arm.split
    point, u, _, length, width = faces(arm, closed)
    n = np.cross(u, Y)
    depth = s.backing
    if closed:
        point = point - Z * s.height
        n = -n
    else:
        L = hubs.layout(arm)
        width = 2 * (L.fork_inner + L.t + depth)
    yield form(
        arm,
        ("closed" if closed else "open") + "_strike",
        [block(point + n * depth / 2, u, Y, (length, width, depth))],
        "aluminium",
    )
    if closed:
        r = arm.tube.outer / 2 + arm.tripod.running
        centre = X * point[0]
        shell = router.cylinder("new", centre, Y, X, r + depth, -length / 2, length / 2)
        ribs = [shell]
        for sign in (-1, 1):
            # Side ribs straddle the bottom tendon at the indexed landing.
            y = sign * (width - depth) / 2
            stop = math.sqrt(r**2 - y**2)
            z = s.landing
            ribs.append(
                block(
                    centre + y * Y - Z * (stop + z) / 2,
                    X,
                    Y,
                    (length, depth, z - stop),
                    "join",
                )
            )
        ribs.append(block(point, u, Y, (length * 2, width * 2, depth * 2), "cut"))
        ribs.append(router.cylinder("cut", centre, Y, X, r, -length, length))
        yield form(arm, "strike_collar", ribs)
    else:
        # Bolt faces outside the web, away from the winding path.
        stock = arm.materials["aluminium"].density
        a = point + n * depth
        tip = point + u * length / 2 + n * depth
        x = arm.arm.roll_bearings[0]
        corners = tuple(
            (v[0], v[2])
            for v in (
                a,
                tip,
                X * x + Z * (s.open_height + 3 * depth),
                X * x + Z * (s.open_height + 6 * depth),
                a + n * 3 * depth,
            )
        )
        cheek = Sheet("landing_cheek", "", depth, stock, corners)
        for sign in (-1, 1):
            placed = Placed(cheek, "XZ", sign * (width - depth) / 2 - depth / 2)
            yield hubs._sheet(f"open_gusset{sign}", placed, stock)


def drum_bolts(arm, solids):
    """Install from the inside before closing the fork. Nuts face outward."""
    stock = catalog.load()
    bolt = stock.bolts["m3_low"]
    layout = hubs.layout(arm)
    inside = layout.fork_inner
    inner = inside - bolt.head[1]
    if inner <= layout.outer + layout.t + hubs.elbow_stack(arm).thin_play / 2:
        raise SpecError("drum bolt heads reach fixed ear")
    for side in (-1, 1):
        if side < 0:
            face = max(
                -p.at[1] + p.size[1] / 2
                for p in solids
                if p.name.startswith("journal_pack1_")
            )
        else:
            c = arm.split.counterweight
            face = c.lane + c.width / 2
        length = catalog.pick(bolt.lengths, face - inside + bolt.nyloc + bolt.pitch)
        for i, h in enumerate(hubs._boss_holes(stock)):
            x, z = h.at
            for key, r, bore, start, width in (
                ("head", bolt.head[0] / 2, 0, inner, bolt.head[1]),
                ("shank", bolt.diameter / 2, 0, inside, length),
                (
                    "nut",
                    bolt.nut[0] / math.sqrt(3),
                    bolt.clearance / 2,
                    face,
                    bolt.nyloc,
                ),
            ):
                yield Solid(
                    f"drum_{side}_{i}_{key}",
                    "tube",
                    (r, bore, width),
                    (x, side * (start + width / 2), z),
                    "y",
                    "steel",
                    arm.materials["steel"].density,
                )


def install(arm, name, solids):
    if name == "upper_arm":
        axle = next(p for p in solids if p.name == "elbow_axle")
        solids.remove(axle)
        for sign in (-1, 1):
            end = axle.size[1] / 2
            length = arm.split.stub
            solids.append(
                Solid(
                    f"trunnion{sign}",
                    "cylinder",
                    (axle.size[0], length, 0),
                    (axle.at[0], sign * (end - length / 2), 0),
                    "y",
                    "steel",
                    axle.density,
                )
            )
        for closed in (False, True):
            solids.extend(landing(arm, closed))
    if name == "elbow_hub":
        solids.extend(drum_bolts(arm, solids))
        solids.extend(strike(arm, False))
    if name == "forearm":
        tube = next(i for i, p in enumerate(solids) if p.name == "tube")
        solids[tube] = replace(
            solids[tube], cross_holes=solids[tube].cross_holes + bank.pin_holes(arm)
        )
        solids.extend(bank.components(arm))
        solids.extend(strike(arm, True))
    return solids
