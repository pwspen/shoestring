"""Three independent finger rotors and bonded end-of-shaft angle readers."""

from dataclasses import replace

from robot.arm import claw
from robot.arm.sheet import Hole, Placed, Sheet
from robot.arm.solid import Hinge, Solid, with_mass
from robot.arm.spec import Arm

DIGITS = ("thumb", "index", "middle")


def reader(arm, name, base, shaft, rotor, mount, face, axis, sign=1):
    """Place a magnet on the rotating face and a board on a stationary annular spacer.

    base and shaft locate the same shaft end in the mount and rotor frames.
    """
    t = arm.tripod
    diameter, depth = t.magnet
    w, h, thick = t.board
    if axis == "y":
        w = h = t.pitch_board

    def orient(x, y, z):
        return (x, z, y) if axis == "y" else (x, y, z)

    def at(origin, distance):
        return tuple(
            a + b for a, b in zip(origin, orient(0, 0, sign * distance), strict=True)
        )

    rotor.append(
        Solid(
            name + "_magnet",
            "cylinder",
            (diameter / 2, depth, 0),
            at(shaft, depth / 2),
            axis,
            "magnet",
            arm.materials["magnet"].density,
        )
    )
    standoff = depth + t.gap
    mount.append(
        Solid(
            name + "_seat",
            "tube",
            (min(w, h) / 2, face + t.clearance, standoff),
            at(base, standoff / 2),
            axis,
            "petg",
            arm.materials["petg"].density,
        )
    )
    board = Solid(
        name + "_encoder",
        "box",
        orient(w, h, thick),
        at(base, standoff + thick / 2),
        axis,
        "pcb",
        0,
    )
    if axis == "y":
        board = replace(board, shape="cylinder", size=(w / 2, thick, 0))
    mount.append(with_mass(board, t.board_mass * w * h / (t.board[0] * t.board[1])))


def spacing(arm):
    return arm.claw.width + arm.tripod.web + 2 * arm.tripod.clearance


def cheeks(arm: Arm, common=False):
    """Outer cheeks support just one pivot. The inner two also support the thumb."""
    t, c = arm.tripod, arm.claw
    reach = arm.links["hand"].length
    r = c.pin + t.running + t.liner
    for i in range(4):
        z = (i - 1.5) * spacing(arm)
        centres = (
            (0.0,)
            if common
            else ((-c.offset, c.offset) if i in (1, 2) else (-c.offset,))
        )
        low, high = centres[0] - c.pivot, centres[-1] + c.pivot
        start, end = t.anchor + t.plate, reach + c.pivot
        profile = Sheet(
            "web",
            "",
            t.web,
            arm.materials["carbon"].density,
            outline=((start, low), (end, low), (end, high), (start, high)),
            corners=(0, c.pivot, c.pivot, 0),
            holes=tuple(Hole((reach, y), 2 * r) for y in centres)
            + tuple(Hole(((reach + start) / 2, y), t.web_relief) for y in centres),
        )
        yield claw._profile(f"web{i}", Placed(profile, "XY", z - t.web / 2), "carbon")
        for j, y in enumerate(centres):
            yield Solid(
                f"bush{i}_{j}",
                "tube",
                (r, c.pin + t.running, t.web),
                (reach, y, z),
                "z",
                "petg",
                arm.materials["petg"].density,
            )


def digits(arm: Arm, bodies, hinges):
    c, t = arm.claw, arm.tripod
    palm = bodies["hand"]
    palm.extend(cheeks(arm))
    finger = claw.finger(arm)
    length = spacing(arm) + t.web
    for name, side, lane in zip(DIGITS, (1, -1, -1), (0, 1, -1), strict=True):
        x, y, z = arm.links["hand"].length, side * c.offset, lane * spacing(arm)
        hinges.append(
            Hinge(
                name,
                "hand",
                name,
                (0, 0, side),
                (x, y, z),
                range=t.finger_range,
                driven=True,
            )
        )
        rotor = [finger if side == 1 else claw.opposite(finger)]
        rotor.append(
            Solid(
                name + "_shaft",
                "tube",
                (c.pin, t.shaft_bore / 2, length),
                (0, 0, 0),
                "z",
                "carbon",
                arm.materials["carbon"].density,
            )
        )
        sign = lane or 1
        end = sign * length / 2
        reader(arm, name, (x, y, z + end), (0, 0, end), rotor, palm, c.pin, "z", sign)
        bodies[name] = rotor
