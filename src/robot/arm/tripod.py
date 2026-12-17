"""Six pullers. Three parallel wrist tendons at neutral, one curl per digit.

The attachment holes and inverse kinematics use the same end points. Free
lengths exclude constant routing and spring compression. Radians and metres.
"""

import math
from dataclasses import replace

import numpy as np

from robot.arm import bowden, catalog, claw, hand, hubs, parts
from robot.arm.sheet import Hole, Placed, Sheet
from robot.arm.solid import Hinge, Solid
from robot.arm.spec import Arm, SpecError

DIGITS = hand.DIGITS
CHANNELS = ("wrist_A", "thumb", "wrist_B", "index", "wrist_C", "middle")


def eyes(arm: Arm):
    # Station one points up, with positive bank angle towards forearm +Y.
    return [
        (arm.tripod.radius * math.sin(a), arm.tripod.radius * math.cos(a))
        for a in (0, math.tau / 3, 2 * math.tau / 3)
    ]


def project(t, pitch, side):
    """Closest pointing direction on the command cone, preserving azimuth (radians)."""
    angle = math.radians(t.tilt)
    forward = math.cos(pitch) * math.cos(side)
    if forward >= math.cos(angle) - 1e-12:
        return pitch, side
    y, z = math.sin(side), math.sin(pitch) * math.cos(side)
    scale = math.sin(angle) / math.hypot(y, z)
    return math.atan2(z * scale, math.cos(angle)), math.asin(y * scale)


def spans(arm, pitch, side):
    t = arm.tripod
    radial = np.asarray(eyes(arm))
    start = np.column_stack((np.full(3, -t.guide), radial))
    end = (
        np.column_stack((np.full(3, t.anchor), radial)) @ bowden.rotation(pitch, side).T
    )
    return np.stack((start, end), axis=1)


def wrist(arm: Arm, flex, deviation):
    """Line lengths and their derivatives for pitch followed by local deviation."""
    s, c = math.sin(flex), math.cos(flex)
    start, end = spans(arm, flex, deviation).transpose(1, 0, 2)
    span = end - start
    length = np.linalg.norm(span, axis=1)
    unit = span / length[:, None]
    df = np.cross((0, -1, 0), end)
    dd = np.cross((-s, 0, c), end)
    return length, np.column_stack([(unit * d).sum(axis=1) for d in (df, dd)])


def compliance():
    """Drum travel per newton of line force, both moving-idler legs included."""
    return 4 / catalog.load().idler_spring.rate


def limits(arm):
    """Tension interval for each of the six lines, spring stops and drive combined."""
    # Two near-parallel legs load the moving idler. Nominal static limits.
    guide = arm.bank.guide
    rate = catalog.load().idler_spring.rate / 2
    preload, travel = guide.preload, guide.travel
    capacity = 2 * arm.motors["sts3215"].continuous / np.array(arm.bank.pitches)
    return rate * preload, np.minimum(capacity, rate * (preload + travel))


def pulls(arm: Arm, flex, deviation, openings, torque=(0.0, 0.0)):
    """Signed take-up from wrist neutral and fingers open, and wrist tensions.

    A pull shortens a line. Solve -Jᵀ T = torque with prescribed mean tension.
    Finger lines run in constant-length housings between fixed seats.
    """
    if arm.bank.count != len(CHANNELS) or len(openings) != len(DIGITS):
        raise SpecError("tripod requires six pullers and three finger angles")
    t = arm.tripod
    angle = math.radians(t.tilt)
    lo, hi = map(math.radians, t.finger_range)
    if not (
        abs(flex) <= angle + 1e-7
        and abs(deviation) <= angle + 1e-7
        and math.cos(flex) * math.cos(deviation) >= math.cos(angle) - 1e-7
        and all(lo - 1e-7 <= a <= hi + 1e-7 for a in openings)
    ):
        raise SpecError("outside tripod joint limits")
    length, jac = wrist(arm, flex, deviation)
    tension = np.linalg.solve(
        np.vstack((-jac.T, np.ones(3))), [*torque, 3 * t.pretension]
    )
    lower, upper = limits(arm)
    if not np.all((tension > lower) & (tension < upper[::2])):
        raise SpecError("wrist tension outside sensing or continuous torque range")
    line = np.empty(6)
    line[::2] = t.guide + t.anchor - length
    line[1::2] = t.finger_radius * (hi - np.asarray(openings))
    return line, tension


def assembly(arm: Arm, closed=True):
    """Replace the old pitch/roll and mirrored claw downstream of the yoke."""
    if not arm.bank.enabled or arm.bank.count != 6:
        raise SpecError("tripod needs an enabled six-station bank")
    t = arm.tripod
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
    palm = []
    carrier = bodies["carrier"]
    hand.reader(
        arm,
        "wrist_pitch",
        (x, outer, 0),
        (0, outer, 0),
        carrier,
        fore,
        bearing.outer / 2,
        "y",
    )
    lug = Sheet(
        "lug",
        "",
        t.lug,
        density,
        outline=((-half, -half), (t.anchor, -half), (t.anchor, half), (-half, half)),
        corners=(half, 0, 0, half),
        holes=(Hole((0, 0), 2 * (pin + t.running)),),
    )
    for sign in (-1, 1):
        z = sign * (half + t.clearance + t.lug / 2)
        palm.append(
            claw._profile(
                f"lug{sign}", Placed(lug, "XY", z - t.lug / 2), "petg", printed=True
            )
        )
        h = t.lug + t.clearance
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
    end = half + t.clearance + t.lug
    hand.reader(
        arm, "wrist_yaw", (0, 0, end), (0, 0, end), carrier, palm, t.magnet[0] / 2, "z"
    )
    # A window slips over the yoke ears just beyond the tube end.
    w = outer + t.running
    height = hubs.yoke_sheet(arm, hubs.layout(arm)).bounds[1][1] + t.clearance
    window = Sheet(
        "slot",
        "",
        t.lug,
        density,
        outline=((-w, -height), (w, -height), (w, height), (-w, height)),
    )
    plate = Sheet(
        "guide",
        "",
        t.plate,
        arm.materials["carbon"].density,
        disc=2 * (t.radius + t.rim),
        holes=tuple(Hole(pt, t.eye) for pt in eyes(arm) + bowden.ports(t)),
        windows=(window,),
    )
    fore.append(
        claw._profile(
            "line_guide", Placed(plate, "YZ", x - t.guide - t.plate), "carbon"
        )
    )
    fore.extend(bowden.sockets(arm, x - t.guide, True))
    palm.extend(bowden.sockets(arm, t.anchor, False))
    windows = tuple(
        Hole((t.window_radius * math.cos(a), t.window_radius * math.sin(a)), t.window)
        for a in np.arange(6) * math.pi / 3
    )
    palm_plate = replace(
        plate,
        name="anchor",
        windows=(),
        holes=(*plate.holes, *windows, Hole((0, 0), t.cross - 2 * t.clearance)),
        thickness=t.plate,
    )
    palm.append(claw._profile("anchor", Placed(palm_plate, "YZ", t.anchor), "carbon"))
    board = Solid(
        "hand_can",
        "box",
        t.mcu,
        (t.anchor + t.plate + t.mcu[0] / 2, 0, 0),
        "x",
        "pcb",
        0,
    )
    palm.append(replace(board, density=t.mcu_mass / board.volume))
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
    hand.digits(arm, bodies, distal)
    hinges[wrist : arm.index["gripper"] + 2] = distal
    return bodies, hinges
