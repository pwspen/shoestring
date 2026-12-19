"""Split-pad tool geometry. Link-local X points towards the cap, Z along curl pins."""

from dataclasses import replace
from math import pi

from robot.arm import grasp, tool
from robot.arm.sheet import Placed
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
    # Recess a flat dorsal strip. The exposed leading edge clears the pulp.
    seat = r - f.nail
    sections.append(
        Section(
            "cut",
            (0, 0, -r),
            (1, 0, 0),
            (0, 1, 0),
            (
                (0, side * seat),
                (x + r, side * seat),
                (x + r, side * 2 * r),
                (0, side * 2 * r),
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
    yield box(
        arm,
        "nail",
        (length + f.nail, f.nail, f.core),
        ((h + x + r + f.nail) / 2, side * (seat + f.nail / 2), 0),
    )


def turns(arm, distal):
    """Close-wound first estimate, neglect leg compliance and coil shrinkage."""
    f = arm.fingers
    rate = f.knuckle * f.gradient
    if distal:
        rate *= arm.tripod.finger_range[1] / f.bend
    return f.modulus * f.wire**4 / (64 * f.coil * rate)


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
        base.append(
            tube(
                arm,
                name + f"_ear{sign}",
                f.knuckle,
                bore,
                f.ear,
                (x, y, level),
                axis="z",
            )
        )
        span = f.relief - f.knuckle / 2
        base.append(
            box(
                arm,
                name + f"_cheek{sign}",
                (span, f.rib, f.ear),
                (x - f.relief + span / 2, y, level),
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
        tube(arm, "drum", groove, bore, ledge, (0, 0, bottom + ledge / 2), axis="z")
    )
    moving.append(
        tube(arm, "cup", f.knuckle, recess, f.pocket, (0, 0, ledge / 2), axis="z")
    )
    wire = tube(
        arm, "torsion", outer, inner, n * f.wire, (0, 0, ledge / 2), "steel", "z"
    )
    moving.append(with_mass(wire, wire.mass * pi / 4))
    moving.append(
        box(
            arm,
            "neck",
            (f.relief - recess, f.rib, f.barrel),
            ((f.relief + recess) / 2, 0, 0),
        )
    )


def palm(arm):
    """Keyed blank, stand-offs straddling the exposed leads, and a transverse rail."""
    f, t = arm.fingers, arm.tripod
    plate = Placed(tool.blank(arm), "YZ", tool.face(t))
    yield Solid(
        "shoe",
        "box",
        plate.size,
        plate.centre,
        "x",
        "aluminium",
        arm.materials["aluminium"].density,
        plate,
    )
    w = f.rib
    front = tool.face(t) + t.adapter
    pivot = f.station - f.setback
    bridge = pivot - f.tail - 2 * w
    for y in (-f.lane, f.lane):
        for z in (-f.lane, f.lane):
            yield box(
                arm,
                f"post{y:g}_{z:g}",
                (bridge - front, w, w),
                ((bridge + front) / 2, y, z),
            )
    for z in (-f.lane, f.lane):
        yield box(arm, f"rail{z:g}", (w, 2 * (f.offset + 2 * w), w), (bridge, 0, z))
    for sign in (-1, 1):
        yield box(
            arm, f"cross{sign}", (w, w, 2 * f.lane + w), (bridge, sign * f.offset, 0)
        )
    end = f.station - f.relief
    yield box(
        arm,
        "thumb_mount",
        (end - bridge, w, 2 * f.lane),
        ((end + bridge) / 2, f.offset, 0),
    )
    # Outboard bearing support leaves room for the two inward moving tails.
    support = box(
        arm,
        "side_mount",
        (pivot - bridge + w, w, 2 * f.lane + w),
        ((bridge + pivot) / 2, -f.offset - 1.5 * w, 0),
    )
    support = replace(
        support,
        cross_holes=tuple((pivot, sign * f.lane, f.pin / 2) for sign in (-1, 1)),
    )
    yield with_mass(support, support.mass + f.extras + 3 * t.link_mass)
    for sign in (-1, 1):
        yield Solid(
            f"yaw_pin{sign}",
            "cylinder",
            (f.pin / 2, 2 * w, 0),
            (pivot, -f.offset - w / 2, sign * f.lane),
            "y",
            "steel",
            arm.materials["steel"].density,
        )


def install(arm, bodies, hinges):
    f = arm.fingers
    grasp.Drive(arm)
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
                box(arm, "tail", (f.tail, w, w), (-(f.tail + w) / 2, 0, 0)),
                box(
                    arm,
                    "mount",
                    (f.setback - f.relief - w / 2, w, 2 * f.lane - w),
                    ((f.setback - f.relief + w / 2) / 2, 0, 0),
                ),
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
