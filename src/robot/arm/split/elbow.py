"""Paired trunnions and the closed stop. Faces parallel at bottom-out."""

import math

import numpy as np

from robot.arm import catalog, hubs, router
from robot.arm.solid import Solid
from robot.arm.spec import SpecError
from robot.arm.split import shaft
from robot.arm.split.bank import X, Y, Z, block, form


def landing(arm):
    """Project the closed rim contact into the fixed upper-arm frame."""
    s = arm.split
    radius, length, width = s.closed_face
    angle = math.radians(s.range[1])
    u = X * math.cos(angle) + Z * math.sin(angle)
    n = np.cross(u, Y)
    point = radius * X + Z * (s.height - s.landing)
    # Project the mating plane back into the fixed upper-arm frame.
    fixed = X * (arm.links["upper_arm"].length + point @ u) + Z * (point @ n)
    pad = arm.stops.pad
    base = fixed + Z * pad * (1 - arm.stops.compression)
    depth = abs(base[2]) - arm.tube.outer / 2
    if depth <= 0:
        raise ValueError("landing intersects upper tube")
    depth += s.backing
    saddle = block(base + Z * depth / 2, X, Y, (length, width, depth))
    seat = router.cylinder("cut", base * X, Y, X, arm.tube.outer / 2, -length, length)
    yield form(arm, "closed_pedestal", [saddle, seat], "aluminium")
    # The tapered rim touches on its generator, so both hard rails
    # must cross the centreline. Leave the pad between them.
    h = pad * (1 - arm.stops.compression)
    for i in (-1, 1):
        yield form(
            arm,
            f"closed_stop{i}",
            [
                block(
                    base - Z * h / 2 + i * X * (length - s.backing) / 2,
                    X,
                    Y,
                    (s.backing, width, h),
                )
            ],
            "aluminium",
        )
    yield form(
        arm,
        "closed_bumper",
        [block(base - Z * pad / 2, X, Y, (length - 2 * s.backing, width, pad))],
        "tpu",
    )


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
        solids.extend(landing(arm))
    if name == "elbow_hub":
        solids.extend(drum_bolts(arm, solids))
        solids.extend(shaft.fixed(arm))
    if name == "forearm":
        solids.extend(shaft.rotor(arm))
    return solids
