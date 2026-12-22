"""Compact roll cartridge. The fork carries the belt load, the tube carries bending."""

import math
from dataclasses import dataclass, replace
from typing import TYPE_CHECKING

from robot.arm import catalog
from robot.arm.sheet import Hole, Placed, Sheet
from robot.arm.solid import Fastener, Solid, with_mass
from robot.arm.spec import Arm, SpecError

if TYPE_CHECKING:
    from robot.arm.hubs import Belt


@dataclass(frozen=True)
class Drive:
    y: float
    z: float
    floor: float
    shaft_start: float
    wall: float
    span_force: float
    overload: float
    stroke: float
    spring_force: float
    solid_margin: float
    reader_span: float


def layout(arm: Arm, belt: "Belt") -> Drive:
    c, g = catalog.load(), arm.compact
    r, d, s = c.roll, c.inner_drive, c.roll_spring
    j = arm.joints[arm.index["forearm_roll"]]
    motor = arm.motors[j.motor]
    if not 0 <= g.offset < belt.centres:
        raise SpecError("roll pinion offset exceeds belt centres")
    z = arm.links["elbow_hub"].end[2] - math.sqrt(belt.centres**2 - g.offset**2)
    floor = z - c.motors[j.motor].body[1] / 2
    start = (
        g.belt_x
        - r.pinion_face / 2
        - r.hub_depth
        - g.lash
        - 2 * c.bearings[r.shaft_bearing].width
    )
    if not g.belt_x + r.pinion_face / 2 < start + d.shaft < g.servo_face - d.spline:
        raise SpecError("roll shaft cannot engage coupling")
    wall = belt.large - sum(d.tooth[:2]) - d.bush[1] / 2
    if wall <= 0 or not arm.tube.outer < d.bush[0] < d.bush[1]:
        raise SpecError("roll tooth root or running clearance lost")
    angle = math.radians(arm.arm.roll_stop)
    stroke = g.arm * math.tan(angle)
    preload = s.free - g.installed
    margin = g.installed - stroke - s.solid
    if preload <= stroke or margin <= 0 or s.outer >= min(g.window, arm.arm.roll_pack):
        raise SpecError("roll springs unload, bind or foul channel")
    if not math.isclose(
        4 * s.rate * g.arm**2, arm.arm.series_stiffness * j.ratio**2, rel_tol=0.02
    ):
        raise SpecError("roll spring rate misses stiffness target")
    if (
        math.hypot(g.arm + g.window / 2, g.installed + g.vane / 2) >= g.rim
        or g.arm - g.window / 2 <= arm.tube.outer / 2
    ):
        raise SpecError("roll spring window breaks through wall")
    span = 2 * g.sensor_radius * math.sin(angle)
    if (
        span + d.magnet[0] >= g.reader[2] - 2 * g.land
        or d.magnet[0] + 2 * g.sensor_radius * (1 - math.cos(angle))
        >= g.reader[1] - 2 * g.land
        or g.read_gap <= g.lash
        or g.read_gap + d.magnet[1] >= arm.arm.roll_pack + g.plate
    ):
        raise SpecError("roll magnet leaves reader")
    # At the loose end of both vertical slots, check the complete rotating
    # radii against the stationary bearing seat and both pulley flanges.
    minimum = math.hypot(g.offset, arm.links["elbow_hub"].end[2] - z - g.travel)
    if minimum <= max(g.rim + g.tower, g.flange_radius + d.flange / 2):
        raise SpecError("roll tension slots allow a rotary interference")
    journal = c.bearings[r.journal_bearing]
    if not 0 < g.travel or not 0 < g.pilot < journal.outer:
        raise SpecError("roll slot travel or bearing allowance invalid")
    if g.tower <= c.bearings[r.shaft_bearing].outer / 2 or d.bush[2] < r.belt[1]:
        raise SpecError("roll bearing wall or tooth face missing")
    if not journal.bore < g.collar[0] < 2 * (arm.arm.roll_tie - arm.drive.rod[0] / 2):
        raise SpecError("roll collar cannot retain inner race or clear ties")
    seat_gap = arm.arm.roll_bearings[1] - arm.arm.roll_bearings[0] - journal.width
    if g.capture <= 0 or 2 * (g.capture + g.collar[1]) >= seat_gap:
        raise SpecError("roll bearing capture collars do not fit")
    if g.lash <= 0 or motor.continuous / belt.small >= 2 * g.pretension:
        raise SpecError("roll axial clearance or rated slack tension lost")
    return Drive(
        g.offset,
        z,
        floor,
        start,
        wall,
        motor.continuous / belt.small,
        motor.peak / belt.small,
        stroke,
        s.rate * (preload + stroke),
        margin,
        span,
    )


def rectangle(x, y, w, h):
    return tuple(
        (x + i * w / 2, y + j * h / 2) for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))
    )


def profile(name, placed, material, density):
    return Solid(
        name, "box", placed.size, placed.centre, "x", material, density, placed
    )


def fixed(arm: Arm, belt: "Belt", solids, items):
    c, g = catalog.load(), arm.compact
    d, r = c.inner_drive, c.roll
    b = c.bearings[r.shaft_bearing]
    motor = c.motors["sts3215"]
    length, width, depth = motor.body
    m = layout(arm, belt)
    x, y, z = g.belt_x, m.y, m.z
    h = arm.links["elbow_hub"].end[2]
    half = arm.arm.core_sleeve / 2
    plastic = arm.materials["petg"].density
    steel = arm.materials["steel"].density
    alu = arm.materials["aluminium"].density
    cy = y - length / 2 + r.servo_offset
    face = g.servo_face
    rear = face + depth
    neck = face - g.wall
    base = m.floor - g.pad / 2
    if abs(cy) + length / 2 >= half or g.nose >= width / 2:
        raise SpecError("roll servo cannot enter fork")
    solids.append(
        with_mass(
            Solid(
                "roll_servo",
                "box",
                (depth, length, width),
                ((face + rear) / 2, cy, z),
                "x",
                "motor",
                1,
            ),
            motor.mass,
        )
    )
    solids.append(
        Solid(
            "roll_plug",
            "box",
            g.lead,
            (rear + g.lead[0] / 2, y - d.plug_offset, z),
            "x",
            "urethane",
            arm.materials["urethane"].density,
        )
    )

    # One print, driven in from the side before fitting the parallel rods.
    # Drill the two transverse tap pilots through, use a screw from each end.
    m3 = c.bolts["m3"]
    floor = Sheet(
        "floor",
        "",
        2 * half,
        plastic,
        rectangle((neck + rear) / 2, base, rear - neck, g.pad),
        holes=tuple(Hole((station, base), m3.diameter) for station in g.bolts),
    )
    solids.append(profile("roll_floor", Placed(floor, "XZ", -half), "petg", plastic))
    holes = tuple(Hole(p, c.bolts["m2"].clearance) for p in rectangle(cy, z, *d.cover))
    plate = Sheet(
        "face",
        "",
        g.wall,
        plastic,
        rectangle(0, z, 2 * half, width),
        holes=(Hole((y, z), 2 * (g.nose + g.lash)), *holes),
    )
    solids.append(profile("roll_face", Placed(plate, "YZ", neck), "petg", plastic))
    for i, hole in enumerate(holes):
        u, v = hole.at
        head, height = c.bolts["m2"].head
        solids.extend(
            [
                Solid(
                    f"roll_cover{i}",
                    "cylinder",
                    (head / 2, height, 0),
                    (neck - height / 2, u, v),
                    "x",
                    "steel",
                    steel,
                ),
                Solid(
                    f"roll_cover_pin{i}",
                    "cylinder",
                    (c.bolts["m2"].diameter / 2, g.wall, 0),
                    ((neck + face) / 2, u, v),
                    "x",
                    "steel",
                    steel,
                ),
            ]
        )
    # Two seats together in the thick rear web. Connect along the slack side.
    end = m.shaft_start + 2 * b.width
    side = g.wall - half
    # Round seat with a narrow tail. Both pairs of cover screws must
    # be reachable with a straight bit from behind the web.
    radius = g.tower
    half_rib = radius / 2
    join = y - math.sqrt(radius**2 - half_rib**2)
    web = Sheet(
        "web",
        "",
        2 * b.width,
        plastic,
        (
            (side, z - half_rib),
            (join, z - half_rib),
            (y, z - radius),
            (y + radius, z),
            (y, z + radius),
            (join, z + half_rib),
            (side, z + half_rib),
        ),
        arc_centres=(None, (y, z), (y, z), (y, z), (y, z), None, None),
        holes=(Hole((y, z), b.outer),),
    )
    solids.append(
        profile("roll_web", Placed(web, "YZ", m.shaft_start), "petg", plastic)
    )
    solids.append(
        Solid(
            "roll_rib",
            "box",
            (neck - end, 2 * g.wall, g.tower),
            ((neck + end) / 2, side + g.wall, z),
            "x",
            "petg",
            plastic,
        )
    )
    bore = r.pinion_bore / 2
    solids.append(
        Solid(
            "roll_jackshaft",
            "cylinder",
            (bore, d.shaft, 0),
            (m.shaft_start + d.shaft / 2, y, z),
            "x",
            "steel",
            steel,
        )
    )
    for i in range(2):
        solids.append(
            with_mass(
                Solid(
                    f"roll_bearing{i}",
                    "tube",
                    (b.outer / 2, bore, b.width),
                    (m.shaft_start + (i + 0.5) * b.width, y, z),
                    "x",
                    "steel",
                    steel,
                ),
                b.mass,
            )
        )
    # Purchased pinion includes both flanges and the hub in the listed mass.
    w = r.belt[1]
    lip = (r.pinion_face - w) / 2
    pulley = []
    for name, radius, a, t in (
        ("pinion", belt.small, x, w),
        ("pinion_hub", r.pinion_hub / 2, end + g.lash + r.hub_depth / 2, r.hub_depth),
        ("flange0", d.flange / 2, x - (w + lip) / 2, lip),
        ("flange1", d.flange / 2, x + (w + lip) / 2, lip),
    ):
        pulley.append(
            Solid(
                "roll_" + name,
                "tube",
                (radius, bore, t),
                (a, y, z),
                "x",
                "aluminium",
                alu,
            )
        )
    total = sum(p.volume for p in pulley)
    if not arm.split.enabled:
        solids.extend(replace(p, density=d.pulley_mass / total) for p in pulley)
    # Opposed coupling halves with compliant centre, dimensions are targets.
    left = x + r.pinion_face / 2 + g.lash
    right = face - d.spline
    tip = m.shaft_start + d.shaft
    for name, a, bx, inner, material in (
        ("coupling", left, tip, bore, "aluminium"),
        ("spider", tip, right, bore, "urethane"),
        ("horn", right, face, motor.horn.diameter / 2, "aluminium"),
        ("spline", right, face, 0, "steel"),
    ):
        solids.append(
            Solid(
                "roll_" + name,
                "tube" if inner else "cylinder",
                (g.nose, inner, bx - a)
                if inner
                else (motor.horn.diameter / 2, bx - a, 0),
                ((a + bx) / 2, y, z),
                "x",
                material,
                arm.materials[material].density,
            )
        )
    if arm.split.enabled:
        from robot.arm.split import drive

        solids.extend(drive.fixed(arm, belt))
        return
    # Outward normals of the two external tangents in the transverse plane.
    u, v = y / belt.centres, (z - h) / belt.centres
    sine = (belt.large - belt.small) / belt.centres
    for sign in (-1, 1):
        cos = sign * math.sqrt(1 - sine * sine)
        ny, nz = sine * u - cos * v, sine * v + cos * u
        points = tuple(
            (a + ny * rad, bz + nz * rad)
            for a, bz, rad in (
                (0, h, belt.large),
                (y, z, belt.small),
                (y, z, belt.small + r.belt_depth),
                (0, h, belt.large + r.belt_depth),
            )
        )
        run = Sheet("belt", "", w, 1, points)
        solids.append(
            with_mass(
                profile(f"roll_belt{sign:+}", Placed(run, "YZ", x - w / 2), "belt", 1),
                r.belt_mass / 2,
            )
        )
    hold = "roll cartridge HOLD"
    items.extend(
        [
            Fastener(f"B&B {d.part} pulley HOLD", 1, hold),
            Fastener(
                f"Ø{2 * bore * 1000:g} g6 × {d.shaft * 1000:g} ground steel shaft",
                1,
                hold + ", cut from the elbow shaft's bar",
            ),
            Fastener(f"bearing {r.shaft_bearing}", 2, hold),
            Fastener(
                f"{d.pinion}T spline to Ø{2 * bore * 1000:g} flexible coupling HOLD",
                1,
                hold,
            ),
            Fastener("PA2 cover screws, length TBD", 4, hold, pending=True),
            Fastener(f"bearing {r.journal_bearing}", 2, "roll plates HOLD"),
        ]
    )


def pulley(arm: Arm, belt: "Belt"):
    """Rounded tooth-space approximation for fitting. Verify against a belt coupon."""
    c = catalog.load()
    d = c.inner_drive
    addendum, depth, opening = d.tooth
    tip = belt.large - addendum
    root = tip - depth
    n = round(math.tau * belt.large / c.roll.belt[0])
    pts = []
    centres = []
    for i in range(n):
        a = math.tau * i / n
        half = math.asin(opening / (2 * tip))
        for angle, rad in ((a - half, tip), (a, root), (a + half, tip)):
            pts.append((rad * math.cos(angle), rad * math.sin(angle)))
        # Two arcs through the root and an outer land to the next space.
        centre = root + ((tip * math.cos(half) - root) ** 2 + (opening / 2) ** 2) / (
            2 * (tip * math.cos(half) - root)
        )
        centres.extend([(centre * math.cos(a), centre * math.sin(a))] * 2 + [(0, 0)])
    return Sheet(
        "50T",
        "",
        d.bush[2],
        arm.materials["petg"].density,
        tuple(pts),
        holes=(Hole((0, 0), d.bush[1]),),
        arc_centres=tuple(centres),
    )


def rotor(arm: Arm, belt: "Belt", solids, items):
    c, g = catalog.load(), arm.compact
    d, s = c.inner_drive, c.roll_spring
    tube = arm.tube.outer / 2
    plastic = arm.materials["petg"].density

    def ring(name, x, outer, inner, width, mat="petg"):
        solids.append(
            Solid(
                name,
                "tube",
                (outer, inner, width),
                (x, 0, 0),
                "x",
                mat,
                arm.materials[mat].density,
            )
        )

    # Match the actual inner races. Put both backup shoulders between plates.
    od, t = g.collar
    for i, x in enumerate(() if arm.split.enabled else arm.arm.roll_bearings):
        ring(
            f"capture{i}",
            x
            + (1 - 2 * i)
            * (c.bearings[c.roll.journal_bearing].width / 2 + g.capture + t / 2),
            od / 2,
            tube,
            t,
        )
    x = g.belt_x
    bore, outer, w = d.bush
    ring("liner", x, outer / 2, bore / 2, w, "urethane")
    if arm.split.enabled:
        from robot.arm.split import drive

        solids.append(drive.driven(arm, belt))
    else:
        teeth = pulley(arm, belt)
        solids.append(
            profile("driven", Placed(teeth, "YZ", x - w / 2), "petg", plastic)
        )
    ring("thrust", x + (w + t) / 2 + g.lash, od / 2, tube, t)
    flange = x - w / 2 - g.plate
    ring("flange", flange + g.plate / 2, g.flange_radius, bore / 2, g.plate)
    thickness = arm.arm.roll_pack
    back = flange - g.lash - thickness
    mid = back + thickness / 2
    extent = g.installed + g.vane / 2
    windows = []
    for sign in (-1, 1):
        z = sign * g.arm
        windows.append(Sheet("spring", "", 0, 0, rectangle(0, z, 2 * extent, g.window)))
        solids.append(
            Solid(
                f"vane{sign}",
                "box",
                (thickness - 2 * g.lash, g.vane, s.outer - s.wire),
                (mid + 2 * g.lash, 0, z),
                "x",
                "petg",
                plastic,
            )
        )
        for side in (-1, 1):
            spring = Solid(
                f"spring{sign}_{side}",
                "tube",
                (s.outer / 2, s.outer / 2 - s.wire, g.installed),
                (mid, side * (g.vane + g.installed) / 2, z),
                "y",
                "steel",
                1,
            )
            solids.append(with_mass(spring, s.mass))
    # Bond the cage and its lid to the tube. A magnet on the free flange
    # moves under a board on the rotating lid, measuring relative travel.
    radius = g.sensor_radius
    _, rw, rh = g.reader
    windows.append(Sheet("reader", "", 0, 0, rectangle(radius, 0, rw, rh)))
    cage = Sheet(
        "cage",
        "",
        thickness,
        plastic,
        disc=2 * g.rim,
        holes=(Hole((0, 0), 2 * tube),),
        windows=tuple(windows),
    )
    solids.append(profile("cage", Placed(cage, "YZ", back), "petg", plastic))
    # Leave a bonded land around the board. The magnet passes through
    # the smaller lid opening while the flag stays inside the cage.
    opening = replace(
        windows[-1], outline=rectangle(radius, 0, rw - 2 * g.land, rh - 2 * g.land)
    )
    lid = replace(cage, name="lid", thickness=g.plate, windows=(opening,))
    solids.append(profile("lid", Placed(lid, "YZ", back - g.plate), "petg", plastic))
    board = back - g.plate
    solids.append(
        Solid(
            "reader",
            "box",
            g.reader,
            (board - g.reader[0] / 2, radius, 0),
            "x",
            "pcb",
            arm.materials["pcb"].density,
        )
    )
    diameter, length = d.magnet
    start = board + g.read_gap
    solids.append(
        Solid(
            "magnet",
            "cylinder",
            (diameter / 2, length, 0),
            (start + length / 2, radius, 0),
            "x",
            "magnet",
            arm.materials["magnet"].density,
        )
    )
    solids.append(
        Solid(
            "flag",
            "cylinder",
            (diameter / 2, flange - start - length, 0),
            ((flange + start + length) / 2, radius, 0),
            "x",
            "petg",
            plastic,
        )
    )
    # Flex exits toward the bank, moving with the tube.
    depth, width = arm.compact.flex
    solids.append(
        Solid(
            "flex",
            "box",
            (depth, width, g.reader[0]),
            (board - g.reader[0] - depth / 2, radius, 0),
            "x",
            "pcb",
            arm.materials["pcb"].density,
        )
    )
    hold = "roll output HOLD"
    items.extend(
        [
            Fastener(
                f"split liner Ø{bore * 1000:g} × Ø{outer * 1000:g} × {w * 1000:g}",
                1,
                hold,
            ),
            Fastener(
                f"steel spring Ø{s.outer * 1000:g} × {s.free * 1000:g}, {s.rate / 1000:g} N/mm",
                4,
                hold,
            ),
            Fastener(f"magnet Ø{diameter * 1000:g} × {length * 1000:g}", 1, hold),
            Fastener("differential Hall board with flex lead", 1, hold),
            Fastener("structural adhesive, PETG to aluminium (qualify)", 1, hold),
        ]
    )
