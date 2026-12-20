"""Split-pad tool geometry. Link-local X points towards the cap, Z along curl pins."""

from dataclasses import replace
from math import asin, cos, pi, radians, sin, tan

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


def fork_span(arm):
    f = arm.fingers
    return f.barrel / 2 + arm.tripod.clearance + f.ear


def covers(arm):
    """Round the wrap over the two fork ears where a circular wall gets too thin."""
    f, t = arm.fingers, arm.tripod
    y = f.strut / 2 + t.running
    z = fork_span(arm) + t.running
    w = f.wall
    end = f.proximal - f.knuckle - t.clearance
    start = f.proximal - f.relief - w
    for sign in (-1, 1):
        yield Section(
            "join",
            (start, 0, 0),
            (0, sign, 0),
            (0, 0, sign),
            (
                (-y - w, f.knuckle),
                (y + w, f.knuckle),
                (y + w, z),
                (y, z + w),
                (-y, z + w),
                (-y - w, z),
            ),
            end - start,
            ((2, (y, z), pi / 2), (4, (-y, z), pi / 2)),
        )


def pocket(arm, fork=False):
    """Clear the rectangular strut and its axial stack inside the TPU."""
    f, t = arm.fingers, arm.tripod
    w = f.strut / 2 + t.running
    z = (fork_span(arm) if fork else f.barrel / 2) + t.running
    start, end = 0, f.relief + t.running
    if fork:
        start, end = f.proximal - end, f.proximal
    return Section(
        "cut",
        (0, 0, -z),
        bowden.X,
        bowden.Y,
        ((start, -w), (end, -w), (end, w), (start, w)),
        2 * z,
    )


def bevel(arm, side, fork=False):
    """Trim both inside corners to the half-angle plane at maximum curl."""
    f = arm.fingers
    x = f.proximal if fork else 0
    direction = -1 if fork else 1
    over = 2 * f.radius
    angle = radians(f.limit / 2)
    # Set each face back half the running gap normal to the cut.
    x += direction * arm.tripod.clearance / (2 * cos(angle))
    slope = tan(angle)
    return Section(
        "cut",
        (x, 0, -over),
        bowden.X,
        bowden.Y,
        ((0, 0), (0, -side * over), (direction * over * slope, -side * over)),
        2 * over,
    )


def wraps(arm, side):
    """Fit two shells radially around the rigid link between the pins."""
    f, t = arm.fingers, arm.tripod
    h, r = f.knuckle + t.clearance, f.radius
    mid = f.proximal / 2
    core = f.core + t.running
    sleeve = Section(
        "new",
        (0, 0, 0),
        bowden.Z,
        bowden.X,
        ((core, h), (r, h), (r, f.proximal - h), (core, f.proximal - h)),
    )
    for sign in (-1, 1):
        split = Section(
            "cut",
            (0, 0, -2 * r),
            bowden.X,
            bowden.Y,
            ((0, 0), (f.proximal, 0), (f.proximal, -sign * 2 * r), (0, -sign * 2 * r)),
            4 * r,
        )
        sections = [sleeve, *covers(arm), split, pocket(arm), pocket(arm, True)]
        if sign == -side:
            sections.append(bevel(arm, side, True))
        yield Form(
            f"sleeve{sign}",
            "box",
            (2 * (mid - h), r, 2 * (fork_span(arm) + t.running + f.wall)),
            (mid, sign * r / 2, 0),
            "x",
            "tpu",
            arm.materials["tpu"].density,
            printed=True,
            sections=tuple(sections),
        )


def pad(arm, side, lane):
    """Hollow revolved sleeve ending in a hemisphere. Fill only the medial cheek."""
    f = arm.fingers
    r, x, h = f.radius, f.distal, f.knuckle + arm.tripod.clearance
    core = f.core + arm.tripod.running
    depth = f.lane
    # Close the axial socket before the cap. The medial extension is a
    # semicircular extrusion with a flat seam face, tangent to the nose.
    sections = [
        Section(
            "new",
            (0, 0, 0),
            (0, 0, lane or 1),
            (1, 0, 0),
            ((core, h), (r, h), (r, x), (0, x + r), (0, x - r), (core, x - r)),
            arcs=((2, (0, x), pi / 2),),
        )
    ]
    if lane:
        z = -depth if lane > 0 else 0
        back = x - f.cheek
        if arm.split.enabled:
            r -= arm.split.seam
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
    sections.extend((pocket(arm), bevel(arm, side)))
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
        rate *= arm.fingers.curl_range[1] / f.bend
    return f.modulus * f.wire**4 / (64 * f.coil * rate)


def lug(arm, name, at, radius, bore, depth, reach, direction, flared=False):
    """Round the free end and blend into a strut or widen toward a root support."""
    f = arm.fingers
    h = f.strut / 2
    r = f.fillet
    if not (0 < h < radius and r > 0 and 0 < bore < radius):
        raise SpecError("invalid finger fillet or bore")
    origin = (at[0], at[1], at[2] - depth / 2)
    width = 2 * radius
    if flared:
        width = f.flare
        outline = Section(
            "new",
            origin,
            (-1, 0, 0),
            (0, -1, 0),
            ((reach, width / 2), (0, radius), (0, -radius), (reach, -width / 2)),
            depth,
            ((1, (0, 0), pi),),
        )
    else:
        a = asin((h + r) / (radius + r))
        d = (radius + r) * cos(a)
        if d >= reach:
            raise SpecError("finger fillet runs past rib")
        x, y = radius * cos(a), radius * sin(a)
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
        (reach + radius, width, depth),
        (at[0] + direction * (reach - radius) / 2, *at[1:]),
        "x",
        "petg",
        arm.materials["petg"].density,
        printed=True,
        sections=(outline, hole),
    )


def root_reach(arm):
    """Distance from the pair's curl axis to the front of its yoke web."""
    return arm.fingers.knuckle + arm.fingers.ear


def joint(arm, base, moving, at, name):
    """Double-shear fork on parent, single drum on child. Annular spring envelopes."""
    f = arm.fingers
    x, y, z = at
    bore = f.pin / 2 + arm.tripod.running
    gap = f.barrel / 2 + arm.tripod.clearance
    length = 2 * fork_span(arm)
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
    distal = name.endswith("_bend")
    for sign in (-1, 1):
        level = z + sign * (gap + f.ear / 2)
        reach = f.relief
        if name == "thumb":
            reach = x - tool.face(arm.tripod) - f.plate - f.rib
        elif not distal:
            reach = root_reach(arm)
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
                flared=not distal,
            )
        )
    if distal:
        base.append(
            box(
                arm,
                "fork_web",
                (f.ear, f.strut, 2 * gap),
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
        (f.offset + f.flare / 2, -f.lane),
        (f.offset + f.flare / 2, b),
        (-width, b),
        (-width, -height),
    )
    holes = list(tool.pattern(t))
    bolt = catalog.load().bolts["m2"]
    span = fork_span(arm)
    for i in (-1, 0, 1):
        yaw = i != 0
        y = -f.offset + i * (gap + f.bearing / 2) if yaw else f.offset
        half = f.bearing / 2 if yaw else f.flare / 2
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
        else:
            # Keep the full width at both ears. Relieve the base along
            # the thumb disconnect's approach to the drum.
            faces, _, axes = bowden.hand_tangents(arm)
            face, axis = faces[0], axes[0]
            radius = t.link_od / 2 + t.clearance
            # The shorter sheet mount can already clear the lead.
            corner = (face[1] - y - half) * axis[0] + (end - face[0]) * axis[1]
            if corner < radius:
                sections.append(
                    router.cylinder(
                        "cut",
                        tuple(face),
                        bowden.Z,
                        axis,
                        radius,
                        0,
                        (f.station - face[0]) / axis[0],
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


def yoke(arm):
    """Flare the moving support into both root ears beyond the yaw bearing."""
    f = arm.fingers
    w = f.rib
    end = f.setback - root_reach(arm)
    shoulder = end - f.ear
    back = f.tail + f.return_od / 2
    height = 2 * fork_span(arm)
    # The neck must clear the fixed bearing walls through the full splay arc.
    return [
        tube(
            arm,
            "boss",
            w,
            f.pin / 2 + arm.tripod.running,
            w,
            (0, 0, 0),
            axis="y",
        ),
        Form(
            "fork_web",
            "box",
            (end - w / 2, f.flare, height),
            ((end + w / 2) / 2, 0, 0),
            "x",
            "petg",
            arm.materials["petg"].density,
            printed=True,
            sections=(
                Section(
                    "new",
                    (0, 0, -height / 2),
                    bowden.X,
                    bowden.Y,
                    (
                        (w / 2, -w / 2),
                        (shoulder, -w / 2),
                        (end, -f.flare / 2),
                        (end, f.flare / 2),
                        (shoulder, w / 2),
                        (w / 2, w / 2),
                    ),
                    height,
                ),
            ),
        ),
        box(arm, "tail", (back - w / 2, w, w), (-(back + w / 2) / 2, 0, 0)),
    ]


def install(arm, bodies, hinges):
    f = arm.fingers
    grasp.check_mount(arm, grasp.Drive(arm))
    if not (
        0 < f.cheek <= f.radius
        and 0 < f.strut < 2 * f.knuckle < f.flare
        and f.knuckle + arm.tripod.clearance < f.relief < f.distal - f.radius
        and f.setback > root_reach(arm) + f.ear + f.rib
        and fork_span(arm) + arm.tripod.running + f.wall < f.lane
    ):
        raise SpecError("invalid finger strut, support or sleeve")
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
            bodies[parent] = yoke(arm)
        link = name + "_root"
        axis = (0, 0, side)
        joints[root] = Hinge(
            root, parent, link, axis, at, range=arm.fingers.curl_range, driven=True
        )
        bend = name + "_bend"
        end = (f.proximal, 0, 0)
        joints[bend] = Hinge(
            bend, link, name, (0, 0, -side), end, range=(0, f.limit), driven=True
        )
        mid = (f.proximal / 2, 0, 0)
        length = f.proximal - 2 * f.relief
        bodies[link] = [
            *wraps(arm, side),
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
