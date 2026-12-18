"""Three independent finger rotors and bonded end-of-shaft angle readers."""

from dataclasses import replace

from robot.arm import catalog, claw, distribution, tool, wrist_joint
from robot.arm.sheet import Hole, Placed, Sheet
from robot.arm.solid import Hinge, Solid, with_mass
from robot.arm.spec import Arm, SpecError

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
    t = arm.tripod
    return t.cross + 2 * t.clearance + t.web


def lower_axis(arm):
    a, b = distribution.lower_levels(arm.tripod)
    return (a + b) / 2


def ribs(arm):
    """Two paired rotor cheeks and the lower pair plug into a removable shoe."""
    t, c = arm.tripod, arm.claw
    x = arm.links["hand"].length
    rear = tool.face(t)
    front = rear + t.adapter
    alu = arm.materials["aluminium"].density
    bush = t.shaft / 2 + t.liner + t.running
    slots = []
    screws = []
    levels = (spacing(arm) / 2, -spacing(arm) / 2, *distribution.lower_levels(t))
    for i, z in enumerate(levels):
        lower = i >= 2
        centres = (-c.offset,) if lower else (-c.offset, c.offset)
        low, high = centres[0] - c.pivot, centres[-1] + c.pivot
        tabs = (-t.tab_y,) if lower else (-t.tab_y, t.tab_y)
        pts = [(front, low), (x + c.pivot, low), (x + c.pivot, high), (front, high)]
        holes = [Hole((x, u), 2 * bush) for u in centres]
        if not lower:
            holes.append(Hole((x, 0), 2 * (c.pivot - t.clearance - t.web)))
        holes.extend(Hole(((front + x + t.web) / 2, u), t.web_eye) for u in centres)
        for j, y in enumerate(reversed(tabs)):
            tab = y + (t.waist if y > 0 else -t.waist)
            end = wrist_joint.tongue(t, front, tab, 1, t.adapter)
            cut = wrist_joint.slot(t, front, y, 1)
            pts.extend(reversed((*cut, *end) if tab > y else (*end, *cut)))
            slots.append(
                distribution.slot(tab, z, t.tab + 2 * t.running, t.web + 2 * t.running)
            )
            screws.append(Hole((y, z), catalog.load().bolts["m2"].clearance))
            yield from wrist_joint.clamp(arm, f"web{i}_{j}", (rear, y, z), 1, t.adapter)
        part = Sheet(
            "lower" if lower else "finger_rib",
            "",
            t.web,
            alu,
            outline=tuple(pts),
            corners=(0, c.pivot, c.pivot, *([0] * (len(pts) - 3))),
            holes=tuple(holes),
        )
        yield claw._profile(f"web{i}", Placed(part, "XY", z - t.web / 2), "aluminium")
        for j, u in enumerate(centres):
            yield Solid(
                f"bush{i}_{j}",
                "tube",
                (bush, t.shaft / 2 + t.running, t.web),
                (x, u, z),
                "z",
                "petg",
                arm.materials["petg"].density,
            )
    blank = tool.blank(arm)
    b = t.pattern / 2 + t.waist
    bottom = levels[-1] - t.waist
    shoe = replace(
        blank,
        name="shoe",
        outline=(
            (-b, b),
            (-b, bottom),
            (-t.tab_y + t.waist, bottom),
            (-t.tab_y + t.waist, -b),
            (b, -b),
            (b, b),
        ),
        holes=(
            *blank.holes,
            *screws,
            Hole((0, 0), t.palm_eye),
            Hole((-t.tab_y, lower_axis(arm)), t.neck),
        ),
        windows=tuple(slots),
        corners=0,
    )
    yield claw._profile("shoe", Placed(shoe, "YZ", rear), "aluminium")


def rotor(arm, side):
    """A TPU cantilever pinned to a short rigid printed clevis."""
    t, c = arm.tripod, arm.claw
    width = t.cross
    start = c.shoulder[0]
    length = arm.claw_tip[0]
    end = t.root_end
    deep = t.flex_depth
    back = -c.offset
    petg = arm.materials["petg"].density
    if not (
        start + 3 * t.dog <= end < length
        and 0 < t.flex_width < width - 2 * t.cheek
        and t.flex_depth > t.dog
        and 0 < t.toe_depth <= t.flex_depth
        and t.flex_young > 0
    ):
        raise SpecError("invalid flexure taper, pin spacing or clevis fit")
    pins = tuple(
        Hole((u, back + deep / 2), t.dog) for u in (start + t.dog, end - t.dog)
    )
    beam = Sheet(
        "flexure",
        "",
        t.flex_width,
        arm.materials["tpu"].density,
        outline=(
            (start, back),
            (length, back),
            (length, back + t.toe_depth),
            (end, back + deep),
            (start, back + deep),
        ),
        holes=pins,
    )
    radius = c.pivot
    root = Sheet(
        "clevis",
        "",
        t.cheek,
        petg,
        outline=(
            (-radius, -radius),
            (start, back + t.clearance),
            (end, back + t.clearance),
            (end, back + deep),
            (radius, radius),
            (-radius, radius),
        ),
        corners=(radius, 0, 0, 0, radius, radius),
        holes=(
            Hole((0, 0), t.shaft),
            *(Hole((sx * t.dog, t.dog), t.dog) for sx in (-1, 1)),
            *pins,
        ),
    )

    def profile(name, sheet, z):
        return claw._profile(
            name,
            Placed(sheet, "XY", z, mirror_v=side < 0),
            "tpu" if sheet is beam else "petg",
            printed=True,
        )

    yield profile("flexure", beam, -t.flex_width / 2)
    for i, z in enumerate((-width / 2, width / 2 - t.cheek)):
        yield profile(f"clevis{i}", root, z)
    gap = width - 2 * t.cheek
    for i, hole in enumerate(pins):
        u, v = hole.at
        yield Solid(
            f"cross_pin{i}",
            "cylinder",
            (t.dog / 2, width, 0),
            (u, side * v, 0),
            "z",
            "petg",
            petg,
        )
        spacer = (gap - t.flex_width) / 2
        for sign in (-1, 1):
            yield Solid(
                f"collar{i}_{sign}",
                "tube",
                (t.waist / 2, t.dog / 2, spacer),
                (u, side * v, sign * (t.flex_width + spacer) / 2),
                "z",
                "petg",
                petg,
            )
    drum = Sheet(
        "drum",
        "",
        gap,
        arm.materials["petg"].density,
        disc=2 * t.finger_radius - arm.tendon.line,
        holes=(
            Hole((0, 0), t.shaft),
            *(
                Hole((sx * t.dog, sy * t.dog), t.dog)
                for sx in (-1, 1)
                for sy in (-1, 1)
            ),
        ),
    )
    yield claw._profile("drum", Placed(drum, "XY", -gap / 2), "petg", printed=True)
    for sx in (-1, 1):
        yield Solid(
            f"dog{sx}",
            "cylinder",
            (t.dog / 2, width, 0),
            (sx * t.dog, side * t.dog, 0),
            "z",
            "petg",
            arm.materials["petg"].density,
        )
    yield Solid(
        "shaft",
        "cylinder",
        (t.shaft / 2, spacing(arm) + t.web, 0),
        (0, 0, 0),
        "z",
        "steel",
        arm.materials["steel"].density,
    )


def digits(arm: Arm, bodies, hinges):
    c, t = arm.claw, arm.tripod
    palm = bodies["hand"]
    palm.extend(ribs(arm))
    for i, y in enumerate((t.turn_width, -t.turn_width, 0)):
        z = 0 if i < 2 else lower_axis(arm)
        # Bridge to the adjacent cheek on the side away from cable entry.
        sign = -1 if i < 2 else 1
        side = -1 if i == 1 else 1
        edge = c.offset + c.pivot
        land = abs(y) - edge if i < 2 else c.offset - c.pivot
        length = land + (t.waist if i < 2 else t.tab)
        height = t.cross / 2 + t.clearance - t.guide_depth / 2
        centre = (
            t.turn if i < 2 else t.lower_turn - t.guide_od / 2,
            y - side * length / 2,
            z + sign * (height + t.guide_depth) / 2,
        )
        palm.append(
            Solid(
                f"saddle{i}",
                "box",
                (t.guide_od, length, height),
                centre,
                "z",
                "petg",
                arm.materials["petg"].density,
                printed=True,
            )
        )
        guide = Solid(
            f"redirect{i}",
            "tube",
            (t.guide_od / 2, t.guide_id / 2, t.guide_depth),
            (t.turn if i < 2 else t.lower_turn, y, z),
            "z",
            "petg",
            arm.materials["petg"].density,
        )
        palm.append(with_mass(guide, guide.mass + t.link_mass + t.fittings_mass))
    for name, side, z in zip(DIGITS, (1, -1, -1), (0, 0, lower_axis(arm)), strict=True):
        x, y = arm.links["hand"].length, side * c.offset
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
        solids = list(rotor(arm, side))
        sign = -1 if z < 0 else 1
        end = sign * (spacing(arm) + t.web) / 2
        reader(
            arm,
            name,
            (x, y, z + end),
            (0, 0, end),
            solids,
            palm,
            t.magnet[0] / 2,
            "z",
            sign,
        )
        bodies[name] = solids


def flexibility(arm):
    """Initial in-plane tip compliance of the free taper in m/N, fixed at root_end."""
    import numpy as np

    t = arm.tripod
    length = arm.claw_tip[0] - t.root_end
    s, weights = np.polynomial.legendre.leggauss(16)
    x = (1 + s) * length / 2
    depth = t.flex_depth + (t.toe_depth - t.flex_depth) * x / length
    inertia = t.flex_width * depth**3 / 12
    return float(
        length / 2 * (weights @ ((length - x) ** 2 / (t.flex_young * inertia)))
    )
