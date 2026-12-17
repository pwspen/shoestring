"""Six pullers. Three parallel wrist tendons at neutral, one curl per digit.

The attachment holes and inverse kinematics use the same end points. Free
lengths exclude constant routing and spring compression. Radians and metres.
"""

import math
from dataclasses import replace

import numpy as np

from robot.arm import catalog, claw, hubs, parts
from robot.arm.sheet import Hole, Placed, Sheet
from robot.arm.solid import Hinge, Solid
from robot.arm.spec import Arm, SpecError

DIGITS = ("thumb", "index", "middle")
CHANNELS = ("wrist_A", "thumb", "wrist_B", "index", "wrist_C", "middle")


def eyes(arm: Arm):
    # Station one points up, with positive bank angle towards forearm +Y.
    return [
        (arm.tripod.radius * math.sin(a), arm.tripod.radius * math.cos(a))
        for a in (0, math.tau / 3, 2 * math.tau / 3)
    ]


def wrist(arm: Arm, flex, deviation):
    """Line lengths and their derivatives for pitch followed by local deviation."""
    t = arm.tripod
    s, c = math.sin(flex), math.cos(flex)
    u, v = math.sin(deviation), math.cos(deviation)
    y, z = np.array(eyes(arm)).T
    forward = t.anchor * v - y * u
    side = t.anchor * u + y * v
    end = np.column_stack((c * forward - s * z, side, s * forward + c * z))
    span = end - np.column_stack((np.full(3, -t.guide), y, z))
    length = np.linalg.norm(span, axis=1)
    unit = span / length[:, None]
    df = np.cross((0, -1, 0), end)
    dd = np.cross((-s, 0, c), end)
    return length, np.column_stack([(unit * d).sum(axis=1) for d in (df, dd)])


def pulls(arm: Arm, flex, deviation, openings, torque=(0.0, 0.0)):
    """Signed take-up from wrist neutral and fingers open, and wrist tensions.

    A pull shortens a line. Solve -Jᵀ T = torque with prescribed mean tension.
    Finger lines assume neutral routing through the two wrist axes.
    """
    if arm.bank.count != len(CHANNELS) or len(openings) != len(DIGITS):
        raise SpecError("tripod requires six pullers and three finger angles")
    t = arm.tripod
    angle = math.radians(t.tilt)
    lo, hi = map(math.radians, t.finger_range)
    if not (
        abs(flex) <= angle + 1e-7
        and abs(deviation) <= angle + 1e-7
        and all(lo - 1e-7 <= a <= hi + 1e-7 for a in openings)
    ):
        raise SpecError("outside tripod joint limits")
    length, jac = wrist(arm, flex, deviation)
    tension = np.linalg.solve(
        np.vstack((-jac.T, np.ones(3))), [*torque, 3 * t.pretension]
    )
    if arm.fixed_bank:
        # Two near-parallel legs load the moving idler. Nominal static limits.
        s = arm.bank.study
        rate = catalog.load().idler_spring.rate / 2
        preload, travel = s.preload, s.travel
    else:
        rate = catalog.load().bank_spring.rate
        preload, travel = arm.bank.preload_travel, arm.bank.stroke
    capacity = 2 * arm.motors["sts3215"].continuous / np.array(arm.bank.pitches[::2])
    if not np.all(
        (tension > rate * preload)
        & (tension < np.minimum(capacity, rate * (preload + travel)))
    ):
        raise SpecError("wrist tension outside sensing or continuous torque range")
    line = np.empty(6)
    line[::2] = t.guide + t.anchor - length
    line[1::2] = t.finger_radius * (hi - np.asarray(openings))
    return line, tension


def _palm(arm):
    """Two rows of pins. One central thumb opposes two staggered fingers."""
    c, t = arm.claw, arm.tripod
    reach = arm.links["hand"].length
    start = c.housing_start + c.housing[0]
    end = reach + c.pivot
    half = c.offset + c.pivot
    spacing = c.width + c.cheek + 2 * t.clearance
    plate = Sheet(
        "web",
        "",
        c.cheek,
        arm.materials["petg"].density,
        outline=((start, -half), (end, -half), (end, half), (start, half)),
        corners=(0, c.pivot, c.pivot, 0),
        holes=tuple(Hole((reach, sign * c.offset), 2 * c.pin) for sign in (-1, 1)),
    )
    for i in range(4):
        yield claw._profile(
            f"web{i}",
            Placed(plate, "XY", (i - 1.5) * spacing - c.cheek / 2),
            "petg",
            printed=True,
        )
    for sign in (-1, 1):
        yield Solid(
            f"digit_pin{sign}",
            "cylinder",
            (c.pin, 3 * spacing + 2 * c.cheek, 0),
            arm.claw_hinge(sign),
            "z",
            "aluminium",
            arm.materials["aluminium"].density,
        )


def assembly(arm: Arm, closed=True):
    """Replace the old pitch/roll and mirrored claw downstream of the yoke."""
    if not arm.bank.enabled or arm.bank.count != 6:
        raise SpecError("tripod needs an enabled six-station bank")
    c, t = arm.claw, arm.tripod
    bodies, hinges = parts.assembly(arm, closed, mounted=True)
    del bodies["jaw"], bodies["opposite"]
    fore = bodies["forearm"]
    fore[:] = [s for s in fore if s.name != "yoke_hardware"]
    x = arm.links["forearm"].length
    density = arm.materials["petg"].density
    metal = arm.materials["steel"].density
    bearing = catalog.load().bearings["625"]
    half = t.cross / 2
    pin = bearing.bore / 2
    outer = arm.tube.outer / 2 + hubs.layout(arm).t
    for sign in (-1, 1):
        fore.append(
            Solid(
                f"pitch_race{sign}",
                "tube",
                (bearing.outer / 2, pin, bearing.width),
                (x, sign * (outer - bearing.width / 2), 0),
                "y",
                "steel",
                metal,
            )
        )
    # Split trunnions stop at the block, leaving room for the through pitch pin.
    cross = Solid(
        "cross",
        "box",
        (t.cross,) * 3,
        (0, 0, 0),
        "y",
        "aluminium",
        arm.materials["aluminium"].density,
        cross_holes=((0, 0, pin),),
    )
    bodies["carrier"] = [
        cross,
        Solid(
            "pitch_pin", "cylinder", (pin, 2 * outer, 0), (0, 0, 0), "y", "steel", metal
        ),
    ]
    palm = list(_palm(arm))
    lug = Sheet(
        "lug",
        "",
        c.cheek,
        density,
        outline=((-half, -half), (t.anchor, -half), (t.anchor, half), (-half, half)),
        corners=(half, 0, 0, half),
        holes=(Hole((0, 0), 2 * pin),),
    )
    for sign in (-1, 1):
        z = sign * (half + t.clearance + c.cheek / 2)
        palm.append(
            claw._profile(
                f"lug{sign}", Placed(lug, "XY", z - c.cheek / 2), "petg", printed=True
            )
        )
        h = c.cheek + t.clearance
        bodies["carrier"].append(
            Solid(
                f"trunnion{sign}",
                "cylinder",
                (pin, h, 0),
                (0, 0, sign * (half + h / 2)),
                "z",
                "steel",
                metal,
            )
        )
    # A window slips over the yoke ears just beyond the tube end.
    w = outer + t.clearance
    height = hubs.yoke_sheet(arm, hubs.layout(arm)).bounds[1][1] + t.clearance
    window = Sheet(
        "slot",
        "",
        c.cheek,
        density,
        outline=((-w, -height), (w, -height), (w, height), (-w, height)),
    )
    plate = Sheet(
        "guide",
        "",
        c.cheek,
        density,
        disc=2 * (t.radius + t.rim),
        holes=tuple(Hole(pt, t.eye) for pt in eyes(arm)),
        windows=(window,),
    )
    fore.append(
        claw._profile(
            "line_guide",
            Placed(plate, "YZ", x - t.guide - c.cheek),
            "petg",
            printed=True,
        )
    )
    windows = tuple(
        Hole((t.window_radius * math.cos(a), t.window_radius * math.sin(a)), t.window)
        for a in np.arange(6) * math.pi / 3
    )
    palm_plate = replace(
        plate,
        name="anchor",
        windows=(),
        holes=(*plate.holes, *windows, Hole((0, 0), t.cross - 2 * t.clearance)),
        thickness=c.housing_start + c.housing[0] - t.anchor,
    )
    palm.append(
        claw._profile(
            "anchor", Placed(palm_plate, "YZ", t.anchor), "petg", printed=True
        )
    )
    bodies["hand"] = palm
    wrist = arm.index["wrist_flex"]
    distal = [
        replace(hinges[wrist], range=(-t.tilt, t.tilt)),
        Hinge(
            "wrist_deviation",
            "carrier",
            "hand",
            (0, 0, 1),
            (0, 0, 0),
            range=(-t.tilt, t.tilt),
            driven=True,
        ),
    ]
    finger = claw.finger(arm)
    spacing = c.width + c.cheek + 2 * t.clearance
    for name, side, lane in zip(DIGITS, (1, -1, -1), (0, 1, -1), strict=True):
        bodies[name] = [finger if side == 1 else claw.opposite(finger)]
        distal.append(
            Hinge(
                name,
                "hand",
                name,
                (0, 0, side),
                (arm.links["hand"].length, side * c.offset, lane * spacing),
                range=t.finger_range,
                driven=True,
            )
        )
    hinges[wrist : arm.index["gripper"] + 2] = distal
    return bodies, hinges
