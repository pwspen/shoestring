"""Split-pad tool geometry. Link-local X points towards the cap, Z along curl pins."""

from dataclasses import replace
from math import asin, cos, pi, sin

from robot.arm import bowden, catalog, grasp, router, tool, wrist_joint
from robot.arm.sheet import Hole, Placed, Sheet
from robot.arm.solid import Hinge, Solid, with_mass
from robot.arm.spec import SpecError
from robot.arm.turned import Form, Section

DIGITS = ("thumb", "index", "middle")
BODIES = ("index_yoke", "middle_yoke", *(name + "_root" for name in DIGITS), *DIGITS)


def box(arm, name, size, at):
    return Solid(name, "box", size, at, "x", "petg", arm.materials["petg"].density)


def tube(arm, name, outer, inner, length, at, material="petg", axis="x"):
    return Solid(
        name,
        "tube",
        (outer, inner, length),
        at,
        axis,
        material,
        arm.materials[material].density,
    )


def pad(arm, side, lane):
    """Hollow revolved sleeve ending in a hemisphere. Fill only the medial cheek."""
    f = arm.fingers
    r, x, h = f.radius, f.distal, f.relief
    depth = f.lane
    # Close the axial socket before the cap. The medial extension is a
    # semicircular extrusion with a flat seam face, tangent to the nose.
    sections = [
        Section(
            "new",
            (0, 0, 0),
            (0, 0, lane or 1),
            (1, 0, 0),
            ((f.core, h), (r, h), (r, x), (0, x + r), (0, x - r), (f.core, x - r)),
            arcs=((2, (0, x), pi / 2),),
        )
    ]
    if lane:
        z = -depth if lane > 0 else 0
        back = x - (3 * f.key + arm.tripod.clearance + f.wall)
        sections.append(
            Section(
                "join",
                (0, 0, z),
                (1, 0, 0),
                (0, 1, 0),
                ((x, -r), (x, r), (back, r), (back, -r)),
                depth,
                ((0, (x, 0), pi),),
            )
        )
        # A tapered tongue on the upper finger registers in a slightly
        # deeper groove below. No undercut to catch on release.
        k = f.key
        gap = 0 if lane > 0 else arm.tripod.clearance
        sections.append(
            Section(
                "join" if lane > 0 else "cut",
                (x, r, -lane * depth),
                (1, 0, 0),
                (0, 0, 1),
                (
                    (-3 * k - gap, k),
                    (3 * k + gap, k),
                    (k + gap, -k - gap),
                    (-k - gap, -k - gap),
                ),
                2 * r,
            )
        )
    length = x + r - h
    yield Form(
        "skin",
        "box",
        (length, 2 * r, 2 * r),
        ((x + r + h) / 2, 0, -lane * depth / 4),
        "x",
        "tpu",
        arm.materials["tpu"].density,
        printed=True,
        sections=tuple(sections),
    )


def turns(arm, distal):
    """Close-wound first estimate, neglect leg compliance and coil shrinkage."""
    f = arm.fingers
    rate = f.knuckle * f.gradient
    if distal:
        rate *= arm.tripod.finger_range[1] / f.bend
    return f.modulus * f.wire**4 / (64 * f.coil * rate)


def lug(arm, name, at, radius, bore, depth, reach, direction):
    """Extrude a circular end blended tangentially into both sides of the rib."""
    f = arm.fingers
    h = f.rib / 2
    r = f.fillet
    if not (0 < h < radius and r > 0 and 0 < bore < radius):
        raise SpecError("invalid finger fillet or bore")
    a = asin((h + r) / (radius + r))
    d = (radius + r) * cos(a)
    if d >= reach:
        raise SpecError("finger fillet runs past rib")
    x, y = radius * cos(a), radius * sin(a)
    origin = (at[0], at[1], at[2] - depth / 2)
    outline = Section(
        "new",
        origin,
        (direction, 0, 0),
        (0, direction, 0),
        ((reach, h), (d, h), (x, y), (-radius, 0), (x, -y), (d, -h), (reach, -h)),
        depth,
        (
            (1, (d, h + r), a - pi / 2),
            (2, (0, 0), pi - a),
            (3, (0, 0), pi - a),
            (4, (d, -h - r), a - pi / 2),
        ),
    )
    hole = router.cylinder(
        "cut",
        origin,
        bowden.X,
        bowden.Z,
        bore,
        -arm.tripod.running,
        depth + arm.tripod.running,
    )
    return Form(
        name,
        "box",
        (reach + radius, 2 * radius, depth),
        (at[0] + direction * (reach - radius) / 2, *at[1:]),
        "x",
        "petg",
        arm.materials["petg"].density,
        printed=True,
        sections=(outline, hole),
    )


def joint(arm, base, moving, at, name):
    """Double-shear fork on parent, single drum on child. Annular spring envelopes."""
    f = arm.fingers
    x, y, z = at
    bore = f.pin / 2 + arm.tripod.running
    gap = f.barrel / 2 + arm.tripod.clearance
    length = 2 * (gap + f.ear)
    base.append(
        Solid(
            name + "_pin",
            "cylinder",
            (f.pin / 2, length, 0),
            at,
            "z",
            "steel",
            arm.materials["steel"].density,
        )
    )
    for sign in (-1, 1):
        level = z + sign * (gap + f.ear / 2)
        reach = f.relief
        if name == "thumb":
            reach = x - tool.face(arm.tripod) - f.plate - f.rib
        base.append(
            lug(
                arm,
                name + f"_ear{sign}",
                (x, y, level),
                f.knuckle,
                bore,
                f.ear,
                reach,
                -1,
            )
        )
    distal = name.endswith("_bend")
    if distal:
        base.append(
            box(
                arm,
                "fork_web",
                (f.ear, f.rib, 2 * gap),
                (x - f.relief + f.ear / 2, y, z),
            )
        )
    bottom = -f.barrel / 2
    ledge = f.barrel - f.pocket
    outer = (f.coil + f.wire) / 2
    inner = outer - f.wire
    recess = outer + arm.tripod.clearance
    n = turns(arm, distal)
    if not (
        n * f.wire < f.pocket
        and bore < inner < recess < f.knuckle
        and ledge > arm.tendon.line
    ):
        raise SpecError("torsion spring or cord does not fit drum")
    groove = f.knuckle - arm.tendon.line / 2
    moving.append(
        lug(arm, "drum", (0, 0, bottom + ledge / 2), groove, bore, ledge, f.relief, 1)
    )
    moving.append(
        lug(arm, "cup", (0, 0, ledge / 2), f.knuckle, recess, f.pocket, f.relief, 1)
    )
    wire = tube(
        arm, "torsion", outer, inner, n * f.wire, (0, 0, ledge / 2), "steel", "z"
    )
    moving.append(with_mass(wire, wire.mass * pi / 4))


def palm(arm):
    """Keyed plate with a through window and a pair of bearing walls."""
    f, t = arm.fingers, arm.tripod
    rear = tool.face(t)
    front = rear + f.plate
    pivot = f.station - f.setback
    gap, height = (v / 2 for v in f.window)
    edge = gap + f.bearing
    b = t.pattern / 2 + t.waist
    width = f.offset + edge
    window = Sheet(
        "spring",
        "",
        f.plate,
        0,
        outline=tuple(
            (-f.offset + y, z)
            for y, z in ((-gap, -height), (gap, -height), (gap, height), (-gap, height))
        ),
    )
    # Clip the two lower corners beside the wrist knots and the lower socket.
    low = t.pattern / 2 + t.socket_od / 2
    outline = (
        (-b, -low),
        (b, -low),
        (width, -f.lane),
        (width, b),
        (-width, b),
        (-width, -height),
    )
    holes = list(tool.pattern(t))
    bolt = catalog.load().bolts["m2"]
    span = f.barrel / 2 + t.clearance + f.ear
    for i in (-1, 0, 1):
        yaw = i != 0
        y = -f.offset + i * (gap + f.bearing / 2) if yaw else f.offset
        half = f.bearing / 2 if yaw else f.rib - t.clearance
        high = f.lane + f.rib if yaw else span
        end = pivot + f.rib if yaw else front + f.rib
        start = (front, y, 0)
        sections = [
            replace(
                router.rectangle(
                    start, bowden.Y, bowden.Z, -half, half, -high, high, end - front
                ),
                operation="new",
            )
        ]
        if yaw:
            slot = t.link_od / 2 + t.clearance
            sections.append(
                replace(
                    router.rectangle(
                        (front + f.wall, y, 0),
                        bowden.Y,
                        bowden.Z,
                        -half - t.running,
                        half + t.running,
                        -slot,
                        slot,
                        end - front - f.wall + t.running,
                    ),
                    operation="cut",
                )
            )
        for sign in (-1, 1):
            if yaw:
                sections.append(
                    router.cylinder(
                        "cut",
                        (pivot, y, sign * f.lane),
                        bowden.X,
                        bowden.Y,
                        f.pin / 2,
                        -half - t.running,
                        half + t.running,
                    )
                )
            if f.material == "aluminium":
                z = sign * (f.lane - f.rib if yaw else span / 2)
                holes.append(Hole((y, z), bolt.clearance))
                length = catalog.pick(bolt.lengths, f.plate + bolt.diameter)
                if length >= end - rear or bolt.clearance >= 2 * half:
                    raise SpecError("block screw does not fit hand")
                yield from wrist_joint.screw(
                    bolt, f"block{i}_{sign}", (rear, y, z), length, 1
                )
                sections.append(
                    router.cylinder(
                        "cut",
                        (rear, y, z),
                        bowden.Y,
                        bowden.X,
                        bolt.diameter / 2,
                        0,
                        length + t.running,
                    )
                )
        yield Form(
            f"bearing{i}" if yaw else "thumb_base",
            "box",
            (end - front, 2 * half, 2 * high),
            ((front + end) / 2, y, 0),
            "x",
            "petg",
            arm.materials["petg"].density,
            printed=True,
            sections=tuple(sections),
        )
    plate = Placed(
        Sheet(
            "palm",
            "",
            f.plate,
            arm.materials[f.material].density,
            outline=outline,
            holes=tuple(holes),
            windows=(window,),
        ),
        "YZ",
        rear,
    )
    solid = Solid(
        "palm",
        "box",
        plate.size,
        plate.centre,
        "x",
        f.material,
        plate.sheet.density,
        plate,
        printed=f.material == "petg",
    )
    yield with_mass(solid, solid.mass + f.extras + 3 * t.link_mass)
    for sign in (-1, 1):
        yield Solid(
            f"yaw_pin{sign}",
            "cylinder",
            (f.pin / 2, 2 * edge, 0),
            (pivot, -f.offset, sign * f.lane),
            "y",
            "steel",
            arm.materials["steel"].density,
        )
    yield from tool.fasteners(arm, f.plate)
    yield from bowden.sockets(arm, jointed=True)


def install(arm, bodies, hinges):
    f = arm.fingers
    grasp.check_mount(arm, grasp.Drive(arm))
    base = bodies["hand"]
    base.extend(palm(arm))
    joints = {}
    for name, side, lane, root, yaw in zip(
        DIGITS,
        (1, -1, -1),
        (0, 1, -1),
        ("thumb", "pair", "middle"),
        (None, "splay", "middle_splay"),
        strict=True,
    ):
        parent = "hand"
        at = (f.station, side * f.offset, 0)
        if yaw:
            parent = name + "_yoke"
            anchor = (f.station - f.setback, -f.offset, lane * f.lane)
            joints[yaw] = Hinge(
                yaw,
                "hand",
                parent,
                (0, -lane, 0),
                anchor,
                range=(0, f.splay),
                driven=True,
                follows="splay" if lane < 0 else None,
            )
            at = (f.setback, 0, 0)
            w = f.rib
            end = f.setback - f.relief
            back = f.tail + f.return_od / 2
            height = f.barrel + 2 * (arm.tripod.clearance + f.ear)
            # The fork web itself carries the pivot in double shear.
            bodies[parent] = [
                tube(
                    arm,
                    "boss",
                    w,
                    f.pin / 2 + arm.tripod.running,
                    w,
                    (0, 0, 0),
                    axis="y",
                ),
                box(
                    arm, "fork_web", (end - w / 2, w, height), ((end + w / 2) / 2, 0, 0)
                ),
                box(arm, "tail", (back - w / 2, w, w), (-(back + w / 2) / 2, 0, 0)),
            ]
        link = name + "_root"
        axis = (0, 0, side)
        joints[root] = Hinge(
            root, parent, link, axis, at, range=arm.tripod.finger_range, driven=True
        )
        bend = name + "_bend"
        end = (f.proximal, 0, 0)
        joints[bend] = Hinge(
            bend, link, name, (0, 0, -side), end, range=(0, f.limit), driven=True
        )
        mid = (f.proximal / 2, 0, 0)
        length = f.proximal - 2 * f.relief
        bodies[link] = [
            replace(
                tube(arm, "sleeve", f.radius, f.core, length, mid, "tpu"), printed=True
            ),
            tube(arm, "bone", f.core, f.core - f.wall, length, mid),
        ]
        bodies[name] = list(pad(arm, side, lane))
        length = f.distal - f.radius - f.relief
        bodies[name].append(
            tube(
                arm,
                "bone",
                f.core,
                f.core - f.wall,
                length,
                (f.relief + length / 2, 0, 0),
            )
        )
        joint(arm, bodies[parent], bodies[link], at, name)
        joint(arm, bodies[link], bodies[name], end, bend)
    hinges.extend(joints[k] for k in grasp.AXES)
