"""How each tube end and the elbow are built from sheet, bought parts and a
little PETG: the geometry rules of hardware/arm.md's "Brackets and assembly".

`Layout` works every shared size out once from the catalog and arm.toml (the
pin stacks, the rod's plane, where the shoulder motors sit); the builders then
return a hub's solids in its link's frame and the bill-of-materials lines.
Sheet outlines are in a hub's local plane: u along the tube away from the
pivot, v up, metres.
"""

import math
from dataclasses import dataclass

from robot.arm import catalog as cat
from robot.arm.sheet import Hole, Placed, Point, Sheet, circle_holes
from robot.arm.solid import Item, Solid, lump, with_mass
from robot.arm.spec import Arm, Hub, Part, SpecError, Vec

DISC = 0.048  # a hub disc on a GIM boss: inside the Ø52 boss hole, over the Ø25 bolts
BOSS_HOLE = 0.052
PLATE_HALF = (
    0.024  # a shoulder plate's and its saddle's half width, 4 mm past the journal
)
RING_BEARING = "6808"  # the +y crank ring turns on the lift hub's journal in this
CORE_HEIGHT = 0.05  # the elbow core's z extent
ROLL_SPACER = 0.015  # between the roll axle's bearings
EDGE_TURN = 2.0  # mm of clearance the fork ears keep from the upper-arm tube


def mm(*v: float) -> tuple[float, ...]:
    return tuple(x / 1000 for x in v)


def pt(u: float, v: float) -> tuple[float, float]:
    return (u / 1000, v / 1000)


@dataclass(frozen=True)
class Layout:
    """Shared hub dimensions in metres and the discs that set the motor spacing."""

    t: float  # the flat sheet
    tb: float  # the bent sheet
    outer: float  # tube radius
    inner: float  # tube bore radius
    wall: float
    blade_h: float  # the blade's height inside the tube
    tongue: float  # the blade's half width where it carries the pin
    bolt_u: tuple[float, ...]  # a blade hub's tube bolts, from the pivot along the tube
    tube_spacer: float
    tube_bolt: float
    shoulder_u: tuple[
        float, ...
    ]  # the shoulder's tube bolts from the lift axis; the last is the spring anchor
    shoulder_bolt: float  # through both plates, saddles and the tube
    saddle_x: tuple[float, float]  # a saddle's span along the tube, from the lift axis
    yoke_spacer: float
    yoke_bolt: float
    fork_spacer: float  # blade face to a fork ear's inner face
    fork_inner: float  # a fork ear's inner face, |y|
    core_bolt: float
    pin_shoulder: float  # the elbow pin
    rod_y: float  # the -y rod's plane; the +y rod mirrors it
    crank_y: float  # the -y crank plate's face toward the arm
    fork_planes: tuple[float, float]  # |y| of the two outboard balls
    outer_rod_y: float  # the -y outer rod
    ring_y: float  # the +y crank ring's face toward the arm
    bridge: float  # the standoff length tying crank and ring
    lift_face: float  # +y: the lift motor's boss face
    elbow_face: float  # -y: the elbow motor's boss face, mirrored
    core_x: tuple[float, float]  # the elbow core along the forearm
    axle_x: tuple[float, float]  # the roll bearings' centres along the forearm
    journals: tuple[Sheet, ...]
    crank_discs: tuple[Sheet, ...]
    pan_bolt: float  # through the turret base into the pan motor's boss
    base_z: float  # the turret base plate's lower face, turret frame
    side_half: float  # motor mount radius at the top of each turret side
    fillet_centre: Point  # right leg blend in x,z about the lift axis, left mirrored


def layout(arm: Arm) -> Layout:
    c, g, tube = cat.load(), arm.arm, arm.tube
    flat, bent = c.sheets[g.sheet], c.sheets[g.bend_sheet]
    t, tb = flat.thickness, bent.thickness
    outer, wall = tube.outer / 2, tube.wall
    inner = outer - wall
    m3, m6 = c.bolts["m3"], c.bolts["m6"]
    s8, b688 = c.shoulder_bolts["s8"], c.bearings["688"]
    shim = c.shims["s8"].thickness
    ball = c.rod_ends["pos6"].ball_width
    gim = c.motors["gim8108"]
    assert gim.boss and gim.output_holes

    # The blade fills the bore with 0.3 mm to spare at its corners, to the mm.
    blade_h = (
        math.floor(2 * math.sqrt((inner - 0.0003) ** 2 - (t / 2) ** 2) * 1000) / 1000
    )
    pin = s8.shoulder
    tongue = 1.5 * pin
    n = 3
    bolt_u = tuple(g.bracket + g.clamp * (2 * i + 1) / (2 * n) for i in range(n))

    tube_spacer = cat.nearest(c.spacers["m3"].lengths, inner - t / 2, 0.0005)
    tube_bolt = cat.pick(m3.lengths, 3 * t + 2 * wall + 2 * tube_spacer + m3.nyloc)
    yoke_spacer = cat.nearest(c.spacers["m3"].lengths, 2 * inner, 0.0005)
    yoke_bolt = cat.pick(m3.lengths, 2 * t + 2 * wall + yoke_spacer + m3.nyloc)
    # The shoulder's row ends on the spring anchor and starts past the Ø40
    # journal on the plate; the saddles span it and the tube starts on the axis.
    pitch = g.clamp / n
    shoulder_u = tuple(g.anchor - pitch * (n - 1 - i) for i in range(n))
    journal_r = c.bearings[RING_BEARING].bore / 2
    if shoulder_u[0] - m3.nut[0] / math.sqrt(3) < journal_r + 0.0005:
        raise SpecError("the shoulder bolt row runs into the lift journal")
    # What stands proud of the +y plate's inner face stays 1 mm off the tube.
    if g.sink >= t / 2 or m3.head[1] - g.sink > g.saddle - 0.001:
        raise SpecError("the boss screw heads need a deeper counterbore or saddle")
    reach = gim.output_holes.circle / 2 + m3.head[0] / 2 + 0.001
    saddle_x = (reach, shoulder_u[-1] + pitch / 2)
    if saddle_x[0] >= shoulder_u[0] - m3.clearance:
        raise SpecError("the saddle starts past the first shoulder bolt")
    shoulder_bolt = cat.pick(m3.lengths, 2 * (t + outer + g.saddle) + m3.nyloc)

    # Fork ears clear the upper-arm tube as the elbow folds, so they sit at
    # least EDGE_TURN outside it; the spacer on the pin sets that.
    fork_spacer = cat.pick(c.spacers["m8"].lengths, outer + EDGE_TURN / 1000 - t / 2)
    fork_inner = t / 2 + fork_spacer
    core_bolt = cat.pick(m3.lengths, 2 * t + 2 * fork_inner + m3.nyloc)
    pin_stack = 2 * b688.width + 2 * fork_spacer + t + shim
    pin_shoulder = cat.pick(s8.lengths, pin_stack, at_least=False)
    # The stack overhangs the shoulder; a jam nut must still sit on full thread.
    assert pin_stack - pin_shoulder + m6.thin_nut <= s8.thread_length

    # The shoulder plates straddle the two rod planes. Both planes have
    # to pass OUTSIDE the elbow through-pin at their respective dead centres.
    d = arm.drive
    bridge = cat.nearest(c.standoffs["m6"].lengths, d.bridge, 1e-9)
    ring_y = bridge / 2
    crank_y = -ring_y
    rod_y = crank_y + d.crank_stacks[0][0] + ball / 2
    outer_rod_y = crank_y - t - d.crank_stacks[1][0] - ball / 2
    fork_planes = tuple(fork_inner + t + stack[0] + ball / 2 for stack in d.fork_stacks)
    if max(abs(rod_y + fork_planes[0]), abs(outer_rod_y + fork_planes[1])) > 0.00025:
        raise ValueError("rod-end planes differ by more than 0.25 mm")
    journals = _discs(arm, journal=True)
    crank_discs = _discs(arm, journal=False)
    lift_face = outer + g.saddle + t + sum(s.thickness for s in journals)
    elbow_face = crank_y - t - sum(s.thickness for s in crank_discs)
    if not math.isclose(lift_face, -elbow_face, abs_tol=1e-9):
        raise SpecError("shoulder disc stacks must centre the two motor faces")
    ring_bearing = c.bearings[RING_BEARING]
    assert outer + g.saddle + t <= ring_y
    assert ring_y + ring_bearing.width <= lift_face

    head = s8.head[1]
    core_start = max(tongue + 0.002, d.pins[1][0] + 0.005)  # clear B pin
    first = core_start + head + shim + b688.width / 2
    axle_x = (first, first + b688.width + ROLL_SPACER)
    core_end = axle_x[1] + b688.width / 2 + ROLL_SPACER
    assert core_end <= g.socket - 0.012, "no room for the forearm hub"

    depth = gim.output_holes.depth
    pan_bolt = cat.pick(m3.lengths, tb + 0.6 * depth)
    assert pan_bolt <= tb + depth

    pan = next(p for p in arm.links["turret"].parts if p.motor)
    assert gim.housing_holes
    side_half = (gim.housing_holes.circle + m3.clearance) / 2 + bent.min_edge
    # The leg blend is tangent to the straight edge and the motor circle.
    w, f = g.turret_width / 2, g.turret_fillet
    if not 0 < w < side_half or f <= 0:
        raise SpecError(
            "the turret leg must narrow below the motor with a positive fillet"
        )
    x = w + f
    z = -math.sqrt((side_half + f) ** 2 - x**2)
    if -z >= g.shoulder_height - pan.at[2] - 2 * tb:
        raise SpecError("the turret leg fillet reaches into the bend")
    return Layout(
        t, tb, outer, inner, wall, blade_h, tongue, bolt_u,
        tube_spacer, tube_bolt, shoulder_u, shoulder_bolt, saddle_x, yoke_spacer, yoke_bolt,
        fork_spacer, fork_inner, core_bolt, pin_shoulder,
        rod_y, crank_y, (fork_planes[0],fork_planes[1]), outer_rod_y, ring_y, bridge, lift_face, elbow_face,
        (core_start, core_end), axle_x,
        journals, crank_discs, pan_bolt, pan.at[2], side_half, (x, z),
    )  # fmt: skip


@dataclass
class Build:
    solids: list[Solid]
    items: list[Item]


def _sheet(name: str, placed: Placed, density: float) -> Solid:
    """A placed sheet as a solid: its bounding box, weighing what the sheet does."""
    box = Solid(
        name, "box", placed.size, placed.centre, "x", "aluminium", density, placed
    )
    return with_mass(box, placed.sheet.mass)


def _hardware(name: str, at: Vec, items: list[Item], arm: Arm) -> Solid:
    """One lump standing for a hub's bolts, spacers and bearings."""
    c = cat.load()
    mass = 0.0
    for item in items:
        mass += item.qty * _item_mass(c, item.part)
    return lump(name, mass, at, "steel")


def _item_mass(c: cat.Catalog, part: str) -> float:
    """Mass of one catalog part named as the BOM writes it."""
    kind, _, rest = part.partition(" ")
    if kind == "bearing":
        return c.bearings[rest.split()[0]].mass
    if kind == "bolt":  # "bolt m3 x 0.055"
        key, length = rest.split(" x ")
        return c.bolts[key].mass(float(length))
    if kind == "shoulder":  # "shoulder s8 x 0.05"
        key, length = rest.split(" x ")
        return c.shoulder_bolts[key].mass(float(length))
    if kind == "spacer":  # "spacer m3 x 0.015"
        key, length = rest.split(" x ")
        s = c.spacers[key]
        return 2700 * math.pi / 4 * (s.outer**2 - s.bore**2) * float(length)
    if kind == "nut":  # "nut m3 nyloc"
        bolt = c.bolts[rest.split()[0]]
        return 7850 * bolt.nut[0] ** 2 * bolt.nyloc * 0.6
    if kind == "shim":
        return 0.0003
    if kind == "washer":
        return 0.0002
    if kind == "pin":  # "pin d8 x 0.08"
        key, length = rest.split(" x ")
        return c.pins[key].mass_per_metre * float(length)
    if kind == "standoff":  # "standoff m6 x 0.08"
        key, length = rest.split(" x ")
        s = c.standoffs[key]
        density = 2700 if s.material == "aluminium" else 7850
        return density * (0.866 * s.outer**2 - math.pi / 4 * s.bore**2) * float(length)
    raise ValueError(f"unknown catalog item {part}")


def bolt_item(key: str, length: float, qty: int, where: str) -> Item:
    return Item(f"bolt {key} x {length:.3f}", qty, where)


def _tube_holes(L: Layout, c: cat.Catalog) -> tuple[Hole, ...]:
    m3 = c.bolts["m3"]
    return tuple(Hole((u, 0.0), m3.clearance, "clearance", "M3") for u in L.bolt_u)


def blade_sheet(arm: Arm, L: Layout) -> Sheet:
    """The 1/4 in plate inside a tube end, reaching to the pivot as a tongue."""
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.sheet]
    pin = c.shoulder_bolts["s8"].shoulder
    h, w = L.blade_h / 2, L.tongue
    taper = g.bracket - 0.006
    end = g.bracket + g.clamp
    outline = (
        (-w, -w), (-w, w), (taper, w), (g.bracket, h), (end, h),
        (end, -h), (g.bracket, -h), (taper, -w),
    )  # fmt: skip
    corners = (w, w, 0.0, 0.0, 0.003, 0.003, 0.0, 0.0)
    holes = (
        Hole((0.0, 0.0), pin - sheet.seat_undersize, "seat", "ream 8 H7"),
    ) + _tube_holes(L, c)
    return Sheet("blade", g.sheet, sheet.thickness, arm.materials[sheet.material].density, outline, corners, holes=holes,
                 note="inside the tube end; the pin tongue reaches the pivot")  # fmt: skip


def plate_sheet(arm: Arm, L: Layout) -> Sheet:
    """A shoulder plate: clamps the tube through a saddle, one each side. The
    +y one is the first disc of the lift journal; the boss screws' heads are
    counterbored into its inner face, so one bolt set holds plate and spool."""
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.sheet]
    m3 = c.bolts["m3"]
    w, end = PLATE_HALF, L.saddle_x[1]
    outline = (
        (-w, -w),
        (0.040, -w),
        (end, -0.012),
        (end, 0.012),
        (0.040, w),
        (-w, w),
    )
    holes = _boss_holes(c, sunk=g.sink) + tuple(
        Hole((u, 0.0), m3.clearance, "clearance", "M3 through the saddle and tube")
        for u in L.shoulder_u
    )
    return Sheet("shoulder_plate", g.sheet, sheet.thickness, arm.materials[sheet.material].density, outline, 0.005,
                 holes=holes, note="two per arm; the +y one carries the lift journal, the last bolt is the spring anchor")  # fmt: skip


def _boss_holes(c: cat.Catalog, sunk: float = 0.0) -> tuple[Hole, ...]:
    gim = c.motors["gim8108"]
    assert gim.output_holes
    m3 = c.bolts["m3"]
    note = "GIM boss"
    if sunk:
        note += f", counterbore Ø{(m3.head[0] + 0.0005) * 1000:g} × {sunk * 1000:g}"
    return circle_holes(
        gim.output_holes.count, gim.output_holes.circle, m3.clearance, note=note
    )


def _discs(arm: Arm, *, journal: bool) -> tuple[Sheet, ...]:
    """Boss extensions in order from plate to motor. One cut file per stock."""
    c = cat.load()
    if journal:
        stack = arm.drive.journals
        name = "journal_disc"
        diameter = c.bearings[RING_BEARING].bore
        note = f"lift hub, Ø{diameter * 1000:g} journal for the {RING_BEARING}"
    else:
        stack = arm.drive.crank_discs
        name, diameter = "crank_disc", DISC
        note = "between the crank and the elbow motor's boss"
    discs = []
    for stock, count in stack:
        if stock not in c.sheets or count < 1:
            raise SpecError(f"invalid {name} stock or quantity: {stock} × {count}")
        sheet = c.sheets[stock]
        suffix = "" if stock == arm.arm.sheet else f"_{stock}"
        disc = Sheet(
            name + suffix,
            stock,
            sheet.thickness,
            arm.materials[sheet.material].density,
            disc=diameter,
            holes=_boss_holes(c),
            note=note,
        )
        discs.extend([disc] * count)
    return tuple(discs)


def _boss_items(arm: Arm, grip: float, where: str) -> list[Item]:
    """The boss screws: heads counterbored `sink` into the plate, at least one
    diameter engaged and a millimetre short of the bottom of the boss."""
    c = cat.load()
    holes = c.motors["gim8108"].output_holes
    assert holes
    key = holes.thread
    bolt = c.bolts[key]
    grip -= arm.arm.sink
    length = cat.pick(bolt.lengths, grip + bolt.diameter)
    if length > grip + holes.depth - 0.001 + 1e-9:
        raise SpecError(f"{where}: no stock bolt clears the bottom of the boss")
    return [bolt_item(key, length, holes.count, where)]


def strap_sheet(arm: Arm, L: Layout) -> Sheet:
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.sheet]
    lo, hi = L.bolt_u[0] - 0.005, L.bolt_u[-1] + 0.005
    outline = ((lo, -0.01), (hi, -0.01), (hi, 0.01), (lo, 0.01))
    return Sheet("strap", g.sheet, sheet.thickness, arm.materials[sheet.material].density, outline, 0.003,
                 holes=_tube_holes(L, c), note="spreads the tube bolts' load where no ear is")  # fmt: skip


def yoke_sheet(arm: Arm, L: Layout) -> Sheet:
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.sheet]
    b = c.bearings["625"]
    end = L.bolt_u[-1] + 0.008
    outline = (pt(-14, -14), (end, -0.014), (end, 0.014), pt(-14, 14))
    holes = (
        Hole((0.0, 0.0), c.seat(sheet, b), "seat", "ream 16 H7, 625"),
    ) + _tube_holes(L, c)
    return Sheet("yoke_ear", g.sheet, sheet.thickness, arm.materials[sheet.material].density, outline,
                 (0.014, 0.003, 0.003, 0.014), holes=holes, note="wrist pitch bearing, one each side")  # fmt: skip


def fork_sheet(arm: Arm, L: Layout) -> Sheet:
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.sheet]
    b = c.bearings["688"]
    m3, m5 = c.bolts["m3"], c.bolts["m5"]
    h = arm.links["elbow_hub"].end[2]
    x0, x1 = L.core_x
    (ax, az), (bx, bz) = arm.drive.pins
    # Both lugs face out. Leave a web between the pivot and the offset
    # roll core and a separate tail for the rearward A pin.
    outline = (
        (ax - 0.010, az - 0.010),
        pt(-24, 7),
        pt(-13, -15),
        pt(12, -16),
        (x0, h - 0.026),
        (x1 - 0.002, h - 0.026),
        (x1 - 0.002, h + 0.026),
        (bx - 0.010, h + 0.026),
        (bx - 0.012, bz + 0.009),
        pt(-12, 19),
        (ax - 0.010, az + 0.012),
    )
    bolts = tuple(
        Hole((u, v), m3.clearance, "clearance", "core bolt")
        for u in (x0 + 0.01, x1 - 0.01)
        for v in (h - 0.018, h + 0.018)
    )
    holes = (
        Hole((0.0, 0.0), c.seat(sheet, b), "seat", "ream 16 H7, 688"),
        *(
            Hole(p, m5.tap_drill, "tap", "M5 tapped: rod-end pin")
            for p in arm.drive.pins
        ),
    ) + bolts
    return Sheet("fork_ear", g.sheet, sheet.thickness, arm.materials[sheet.material].density, outline, 0.004, holes=holes,
                 note="elbow hub ear, one each side; both rod ends outboard")  # fmt: skip


def bridge_points(arm: Arm) -> tuple[tuple[float, float], ...]:
    """Angle from +x toward +z in the crank frame, outside the lift sweep."""
    d = arm.drive
    return tuple(
        (
            d.bridge_radius * math.cos(math.radians(a)),
            d.bridge_radius * math.sin(math.radians(a)),
        )
        for a in d.bridge_angles
    )


def _crank_outline(
    arm: Arm,
) -> tuple[tuple[tuple[float, float], ...], tuple[Hole, ...]]:
    c = cat.load()
    m5, m6 = c.bolts["m5"], c.bolts["m6"]
    (ax, az), (bx, bz) = arm.drive.pins
    # Reach the three bridge pads on the unused side of the lift sweep. The
    # rearward lug is an arc the size of the rod eye: at full elevation it
    # points at the turret base.
    pads = bridge_points(arm)
    r = c.rod_ends["pos6"].housing_outer / 2
    lug = [
        (ax + r * math.cos(math.radians(a)), az + r * math.sin(math.radians(a)))
        for a in (205, 160, 115)
    ]
    outline = (
        lug[0],
        pt(-40, -14),
        (pads[0][0] - 0.014, pads[0][1] - 0.005),
        (pads[0][0] - 0.005, pads[0][1] - 0.013),
        (pads[1][0], pads[1][1] - 0.012),
        (pads[2][0] + 0.012, pads[2][1] - 0.011),
        (pads[2][0] + 0.012, pads[2][1] + 0.005),
        pt(35, -15),
        (arm.arm.anchor + 0.009, -0.005),
        (arm.arm.anchor + 0.009, 0.025),
        (bx + 0.012, bz + 0.010),
        (bx - 0.011, bz + 0.010),
        pt(-18, 33),
        lug[2],
        lug[1],
    )
    holes = tuple(
        Hole(p, m5.tap_drill, "tap", "M5 tapped: rod-end pin") for p in arm.drive.pins
    )
    note = "M6 bridge standoff, countersink the outer face"
    bridge = tuple(Hole(p, m6.clearance, "clearance", note) for p in pads)
    return outline, holes + bridge


def crank_sheet(arm: Arm, L: Layout) -> Sheet:
    """The -y crank: bolted to the elbow motor, with the spring anchor."""
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.sheet]
    outline, holes = _crank_outline(arm)
    holes += _boss_holes(c, sunk=g.sink) + (
        Hole(
            (
                g.anchor * math.cos(math.radians(g.anchor_angle)),
                g.anchor * math.sin(math.radians(g.anchor_angle)),
            ),
            c.bolts["m3"].clearance,
            "clearance",
            "spring anchor",
        ),
    )
    return Sheet("crank", g.sheet, sheet.thickness, arm.materials[sheet.material].density, outline, 0.005, holes=holes,
                 note="elbow motor crank, -y, parallel to the forearm")  # fmt: skip


def ring_sheet(arm: Arm, L: Layout) -> Sheet:
    """The +y crank: the same plate on a thin-section bearing round the lift
    hub's journal, tied to the -y crank by the bridge."""
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.sheet]
    bearing = c.bearings[RING_BEARING]
    outline, holes = _crank_outline(arm)
    holes += (
        Hole(
            (0.0, 0.0),
            c.seat(sheet, bearing),
            "seat",
            f"{RING_BEARING} seat: open to 52 H8 or bond",
        ),
    )
    return Sheet("crank_ring", g.sheet, sheet.thickness, arm.materials[sheet.material].density, outline, 0.005,
                 holes=holes, note="elbow crank, +y, on the lift hub's journal")  # fmt: skip


def side_sheet(arm: Arm, L: Layout) -> Sheet:
    """A turret side plate about the lift axis; part of the bent U."""
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.bend_sheet]
    m3 = c.bolts["m3"]
    gim = c.motors["gim8108"]
    assert gim.housing_holes
    w, r = g.turret_width / 2, L.side_half
    bottom = -(g.shoulder_height - L.base_z - L.tb)
    x, z = L.fillet_centre
    # Contact lies on the line between the two circle centres.
    scale = r / (r + g.turret_fillet)
    tx, tz = x * scale, z * scale
    outline = (
        (-w, bottom), (w, bottom), (w, z), (tx, tz),
        (r, 0.0), (0.0, r), (-r, 0.0), (-tx, tz), (-w, z),
    )  # fmt: skip
    cap = (0.0, 0.0)
    centres = (None, None, (x, z), cap, cap, cap, cap, (-x, z), None)
    holes = (Hole((0.0, 0.0), BOSS_HOLE, "plain", "GIM boss passes"),) + circle_holes(
        gim.housing_holes.count,
        gim.housing_holes.circle,
        m3.clearance,
        note="GIM housing",
        start=math.pi / 8,
    )
    return Sheet("turret_side", g.bend_sheet, sheet.thickness, arm.materials[sheet.material].density, outline,
                 arc_centres=centres, holes=holes, part_of="turret_u")  # fmt: skip


def base_sheet(arm: Arm, L: Layout) -> Sheet:
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.bend_sheet]
    m3 = c.bolts["m3"]
    gim = c.motors["gim8108"]
    assert gim.output_holes and gim.boss
    w = g.turret_width / 2
    lo, hi = L.elbow_face - gim.boss[1], L.lift_face + gim.boss[1]
    outline = ((-w, lo), (w, lo), (w, hi), (-w, hi))
    holes = circle_holes(
        gim.output_holes.count,
        gim.output_holes.circle,
        m3.clearance,
        note="pan GIM boss",
    )
    return Sheet(
        "turret_base",
        g.bend_sheet,
        sheet.thickness,
        arm.materials[sheet.material].density,
        outline,
        holes=holes,
        part_of="turret_u",
    )


def turret_flat(arm: Arm, L: Layout) -> Sheet:
    """The U as one flat pattern: side, bend, base, bend, side along u."""
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.bend_sheet]
    side, base = side_sheet(arm, L), base_sheet(arm, L)
    (_, s_lo), (_, s_hi) = side.bounds
    (_, b_lo), (_, b_hi) = base.bounds
    tb = L.tb
    # Each 90° bend occupies one inside radius on each inside face.
    radius = tb
    leg = s_hi - s_lo - radius
    width = b_hi - b_lo - 2 * (tb + radius)
    allowance = math.pi / 2 * (radius + sheet.k_factor * tb)
    w = g.turret_width / 2
    total = 2 * (leg + allowance) + width
    # Rotate the two identical ends into the flat. Omit the two feet of each
    # leg, joining the straight edges across both bends and the base.
    outline = []
    centres = []
    for origin, sign in ((total - s_hi, 1), (s_hi, -1)):
        for p, centre in zip(side.outline[2:], side.arc_centres[2:]):
            outline.append((origin + sign * p[1], -sign * p[0]))
            centres.append(
                (origin + sign * centre[1], -sign * centre[0]) if centre else None
            )
    # Holes: the -y side's, the base's, the +y side's, each in flat-pattern u.
    holes = []
    for hole in side.holes:
        u = s_hi - hole.at[1]  # from the tip of either round end
        for x in (u, total - u):
            holes.append(Hole((x, hole.at[0]), hole.diameter, hole.kind, hole.note))
    pan_u = leg + allowance - (b_lo + tb + radius)
    for hole in base.holes:
        holes.append(
            Hole((pan_u + hole.at[1], hole.at[0]), hole.diameter, hole.kind, hole.note)
        )
    bend = leg + allowance / 2
    bends = tuple(((u, -w), (u, w)) for u in (bend, total - bend))
    return Sheet("turret_u", g.bend_sheet, sheet.thickness, arm.materials[sheet.material].density, tuple(outline),
                 arc_centres=tuple(centres), holes=tuple(holes), bends=bends,
                 note=f"bend up 90° at the BEND lines, inside radius {radius * 1000:.3f} mm, K {sheet.k_factor:g}")  # fmt: skip


def jig_sheet(arm: Arm, L: Layout) -> Sheet:
    """A drill guide for the tube holes: butt its short edge against the tube end."""
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.sheet]
    lo, hi = g.bracket, g.bracket + g.clamp
    outline = ((lo, -0.015), (hi, -0.015), (hi, 0.015), (lo, 0.015))
    holes = tuple(Hole((u, 0.0), 0.003, "plain", "drill guide, 3.0") for u in L.bolt_u)
    return Sheet("tube_jig", g.sheet, sheet.thickness, arm.materials[sheet.material].density, outline, 0.003, holes=holes,
                 note="clamp to the tube with the u=bracket edge at the tube end; drill 3.0, open to 3.4")  # fmt: skip


def shoulder_jig_sheet(arm: Arm, L: Layout) -> Sheet:
    """The shoulder end's drill guide: butt its short edge against the tube end."""
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.sheet]
    hi = L.saddle_x[1]
    outline = ((0.0, -0.015), (hi, -0.015), (hi, 0.015), (0.0, 0.015))
    holes = tuple(
        Hole((u, 0.0), 0.003, "plain", "drill guide, 3.0") for u in L.shoulder_u
    )
    return Sheet("shoulder_jig", g.sheet, sheet.thickness, arm.materials[sheet.material].density, outline, 0.003, holes=holes,
                 note="clamp to the tube with the u=0 edge at the shoulder end; drill 3.0, open to 3.4")  # fmt: skip


def tooling(arm: Arm) -> list[Sheet]:
    L = layout(arm)
    return [jig_sheet(arm, L), shoulder_jig_sheet(arm, L), turret_flat(arm, L)]


def _placed(sheet: Sheet, x0: float, inward: float, y_lo: float) -> Placed:
    return Placed(sheet, "XZ", y_lo, (x0, 0.0), mirror=inward < 0)


def _density(arm: Arm, name: str) -> float:
    return arm.materials[name].density


def build(arm: Arm, link_name: str, hub: Hub) -> Build:
    """A hub's solids in its link's frame and its bought parts."""
    L = layout(arm)
    link = arm.links[link_name]
    inward = 1.0 if hub.x < link.length / 2 else -1.0
    where = f"{link_name} {hub.kind}"
    alu = _density(arm, "aluminium")
    c = cat.load()
    x0, t, R = hub.x, L.t, L.outer
    solids: list[Solid] = []
    items: list[Item] = []

    def tube_clamp(spacer: float, bolt: float, n_spacers: int) -> None:
        items.append(bolt_item("m3", bolt, 3, where))
        items.append(Item("nut m3 nyloc", 3, where))
        items.append(Item(f"spacer m3 x {spacer:.3f}", n_spacers, where))

    if hub.kind == "shoulder":
        # Two plates clamp the tube through printed saddles with one crush
        # spacer across the bore per bolt; the +y plate starts the journal.
        g = arm.arm
        plate = plate_sheet(arm, L)
        land = R + g.saddle
        x_lo, x_hi = L.saddle_x
        length, mid = x_hi - x_lo, x0 + inward * (x_lo + x_hi) / 2
        for side, name in ((1, "plate+"), (-1, "plate-")):
            y_lo = land if side > 0 else -land - t
            solids.append(_sheet(name, _placed(plate, x0, inward, y_lo), alu))
            solids.append(
                Solid(
                    f"saddle{'+-'[side < 0]}",
                    "box",
                    (length, land, 2 * PLATE_HALF),
                    (mid, side * land / 2, 0.0),
                    "x",
                    "petg",
                    _density(arm, "petg"),
                    printed=True,
                    channel=R,
                    channel_at=(mid, 0.0, 0.0),
                )
            )
        y_lo = land + t
        for i, journal in enumerate(L.journals):
            solids.append(
                _sheet(f"journal{i}", _placed(journal, x0, inward, y_lo), alu)
            )
            y_lo += journal.thickness
        tube_clamp(L.yoke_spacer, L.shoulder_bolt, 3)
        items.extend(
            _boss_items(arm, L.lift_face - land, where + " plate to the lift motor")
        )
        hw_at = (mid, 0.0, 0.0)
        solids.append(_hardware("hardware", hw_at, items, arm))

    elif hub.kind == "tongue":
        blade = blade_sheet(arm, L)
        solids.append(_sheet("blade", _placed(blade, x0, inward, -t / 2), alu))
        tube_clamp(L.tube_spacer, L.tube_bolt, 6)
        strap = strap_sheet(arm, L)
        for side, name in ((1, "strap+"), (-1, "strap-")):
            y_lo = R if side > 0 else -R - t
            solids.append(_sheet(name, _placed(strap, x0, inward, y_lo), alu))
        hw_at = (x0 + inward * (arm.arm.bracket + arm.arm.clamp / 2), 0.0, 0.0)
        solids.append(_hardware("hardware", hw_at, items, arm))

    elif hub.kind == "yoke":
        yoke = yoke_sheet(arm, L)
        for side, name in ((1, "yoke+"), (-1, "yoke-")):
            y_lo = R if side > 0 else -R - t
            solids.append(_sheet(name, _placed(yoke, x0, inward, y_lo), alu))
        tube_clamp(L.yoke_spacer, L.yoke_bolt, 3)
        items.append(Item("bearing 625", 2, where))
        s5 = c.shoulder_bolts["s5"]
        carrier = arm.links["carrier"].parts[0].box
        assert carrier
        pin = cat.pick(
            s5.lengths,
            2 * c.bearings["625"].width + carrier[1] + 2 * c.shims["s5"].thickness,
        )
        items.append(Item(f"shoulder s5 x {pin:.3f}", 1, where + " pitch pin"))
        items.append(Item("shim s5", 2, where))
        items.append(Item("nut m4 nyloc", 1, where))
        hw_at = (x0 - arm.arm.bracket - arm.arm.clamp / 2, 0.0, 0.0)
        solids.append(_hardware("hardware", hw_at, items, arm))

    elif hub.kind == "socket":
        g = arm.arm
        petg = _density(arm, "petg")
        x_core = L.core_x[1]
        r = R + 0.004
        neck = Solid(
            "hub_neck",
            "cylinder",
            (r, g.socket - x_core, 0.0),
            ((x_core + g.socket) / 2, 0.0, 0.0),
            "x",
            "petg",
            petg,
            printed=True,
        )
        cup = Solid(
            "hub_cup",
            "tube",
            (r, R, 0.04),
            (g.socket + 0.02, 0.0, 0.0),
            "x",
            "petg",
            petg,
            printed=True,
        )
        total = g.print_masses["forearm_hub"]
        share = neck.volume / (neck.volume + cup.volume)
        solids += [with_mass(neck, total * share), with_mass(cup, total * (1 - share))]
        s8 = c.shoulder_bolts["s8"]
        axle = cat.pick(s8.lengths, L.core_x[1] - (L.core_x[0] + s8.head[1]) + 0.0095)
        items.append(Item(f"shoulder s8 x {axle:.3f}", 1, where + " roll axle"))
        items.append(Item(f"spacer m8 x {ROLL_SPACER:.3f}", 2, where + " roll axle"))
        items.append(Item("shim s8", 1, where))
        items.append(Item("nut m6 nyloc", 1, where + " in the hub's slot"))
        clamp_bolt = cat.pick(
            c.bolts["m3"].lengths,
            0.008 + 2 * L.wall + L.yoke_spacer + c.bolts["m3"].nyloc,
        )
        items.append(bolt_item("m3", clamp_bolt, 2, where + " tube clamp"))
        items.append(Item(f"spacer m3 x {L.yoke_spacer:.3f}", 2, where))
        items.append(Item("nut m3 nyloc", 2, where))
        items.append(Item("washer m3", 4, where))
        solids.append(_hardware("hardware", (g.socket, 0.0, 0.0), items, arm))

    elif hub.kind == "fork":
        fork = fork_sheet(arm, L)
        for side, name in ((1, "fork+"), (-1, "fork-")):
            y_lo = L.fork_inner if side > 0 else -L.fork_inner - t
            solids.append(_sheet(name, _placed(fork, x0, 1.0, y_lo), alu))
        petg = _density(arm, "petg")
        x_lo, x_hi = L.core_x
        core = Solid(
            "elbow_core",
            "box",
            (x_hi - x_lo, 2 * L.fork_inner, CORE_HEIGHT),
            ((x_lo + x_hi) / 2, 0.0, link.end[2]),
            "x",
            "petg",
            petg,
            printed=True,
        )
        solids.append(with_mass(core, arm.arm.print_masses["elbow_core"]))
        items.append(bolt_item("m3", L.core_bolt, 4, where + " core"))
        items.append(Item("nut m3 nyloc", 4, where))
        items.append(Item("bearing 688", 4, where + ": 2 elbow pin, 2 roll axle"))
        items.append(
            Item(f"shoulder s8 x {L.pin_shoulder:.3f}", 1, where + " elbow pin")
        )
        items.append(Item(f"spacer m8 x {L.fork_spacer:.3f}", 2, where + " elbow pin"))
        items.append(Item("shim s8", 2, where))
        items.append(Item("nut m6 thin", 1, where + " elbow pin, with thread locker"))
        # Model the pin at the cut pilot diameter until the blade is reamed.
        bore = c.shoulder_bolts["s8"].shoulder - c.sheets[arm.arm.sheet].seat_undersize
        axle = Solid(
            "elbow_pin",
            "cylinder",
            (bore / 2, 2 * (L.fork_inner + t), 0.0),
            (0.0, 0.0, 0.0),
            "y",
            "steel",
            _density(arm, "steel"),
        )
        solids.append(
            with_mass(axle, sum(it.qty * _item_mass(c, it.part) for it in items))
        )

        pins = _rod_pins(arm, L, fork=True)
        solids.extend(pins.solids)
        items.extend(pins.items)
    else:
        raise ValueError(hub.kind)
    return Build(solids, items)


def _rod_pins(arm: Arm, L: Layout, fork: bool) -> Build:
    """Pin shanks, sleeve stacks and heads on the two sides of each phase."""
    c = cat.load()
    bolt = c.shoulder_bolts["s6"]
    ball = c.rod_ends["pos6"].ball_width
    where = "fork" if fork else "crank"
    stacks = arm.drive.fork_stacks if fork else arm.drive.crank_stacks
    solids: list[Solid] = []
    items: list[Item] = []
    for i, ((x, z), stack) in enumerate(zip(arm.drive.pins, stacks)):
        pin = cat.nearest(bolt.lengths, ball + sum(stack), 1e-8)
        location = f"{where} {'AB'[i]}"
        items.append(Item(f"shoulder s6 x {pin:.3f}", 2, location + ", M5 tip flush"))
        face = L.fork_inner + L.t if fork else L.ring_y + i * L.t
        # Start at either end of the shoulder and finish against the ball.
        # The larger shim OD matters where the pin sweeps around the turret.
        rings = []
        spacer, shim = c.spacers["m6"], c.shims["s6"]
        for j, length in enumerate(stack):
            whole = math.floor(length * 1000) / 1000
            if whole:
                cat.nearest(spacer.lengths, whole, 1e-8)
                rings.append(
                    (
                        f"sleeve{j}",
                        pin - whole if j else 0.0,
                        (spacer.outer / 2, spacer.bore / 2, whole),
                        spacer.material,
                    )
                )
                items.append(
                    Item(
                        f"spacer m6 x {whole:.3f}",
                        2,
                        location + (" head" if j else " plate"),
                    )
                )
            if length > whole:
                assert math.isclose(length - whole, shim.thickness)
                rings.append(
                    (
                        f"shim{j}",
                        pin - length if j else whole,
                        (shim.outer / 2, shim.bore / 2, shim.thickness),
                        "steel",
                    )
                )
                items.append(
                    Item("shim s6", 2, location + (" head" if j else " plate"))
                )
        for side in (-1, 1):
            sign = side if fork or i == 1 else -side
            y = side * face
            prefix = f"pin{i}_{side}"
            for label, start, length, diameter in (
                ("shank", -L.t, pin + L.t, bolt.shoulder),
                ("head", pin, bolt.head[1], bolt.head[0]),
            ):
                solids.append(
                    Solid(
                        prefix + label,
                        "cylinder",
                        (diameter / 2, length, 0.0),
                        (x, y + sign * (start + length / 2), z),
                        "y",
                        "steel",
                        _density(arm, "steel"),
                    )
                )
            for label, start, size, material in rings:
                solids.append(
                    Solid(
                        f"{prefix}_{label}",
                        "tube",
                        size,
                        (x, y + sign * (start + size[2] / 2), z),
                        "y",
                        material,
                        _density(arm, material),
                    )
                )
    return Build(solids, items)


def crank(arm: Arm) -> Build:
    """Origin at shoulder centre. Both sides share the fork's two pin rays."""
    L = layout(arm)
    c = cat.load()
    alu = _density(arm, "aluminium")
    solids = [
        _sheet("crank", Placed(crank_sheet(arm, L), "XZ", L.crank_y - L.t), alu),
        _sheet("ring", Placed(ring_sheet(arm, L), "XZ", L.ring_y), alu),
    ]
    y = L.crank_y - L.t
    for i, disc in enumerate(L.crank_discs):
        y -= disc.thickness
        solids.append(_sheet(f"disc{i}", Placed(disc, "XZ", y), alu))
    items = _boss_items(arm, L.crank_y - L.elbow_face, "crank to the elbow motor")
    solids.append(
        _hardware("boss_hardware", (0.0, L.crank_y - L.t / 2, 0.0), items, arm)
    )
    items.append(
        Item(f"bearing {RING_BEARING}", 1, "crank ring on the lift hub's journal")
    )
    bearing = c.bearings[RING_BEARING]
    seat = c.seat(c.sheets[arm.arm.sheet], bearing)
    ring = Solid(
        "journal_bearing",
        "tube",
        (seat / 2, bearing.bore / 2, bearing.width),
        (0.0, L.ring_y + bearing.width / 2, 0.0),
        "y",
        "steel",
        _density(arm, "steel"),
    )
    solids.append(with_mass(ring, bearing.mass))

    # Flat heads sit flush so the plates' outer faces pass under the motor
    # screw heads as the crank turns.
    csk = c.bolts["m6_csk"]
    assert csk.sunk and csk.head[1] < L.t
    size = cat.pick(csk.lengths, L.t + 0.005)
    posts = bridge_points(arm)
    name = f"standoff m6 x {L.bridge:.3f}"
    items.extend(
        [
            Item(name, len(posts), "crank bridge"),
            bolt_item("m6_csk", size, 2 * len(posts), "crank bridge, flush"),
        ]
    )
    for i, (x, z) in enumerate(posts):
        post = Solid(
            f"bridge{i}",
            "cylinder",
            (c.standoffs["m6"].outer / 2, L.bridge, 0.0),
            (x, 0.0, z),
            "y",
            "aluminium",
            alu,
        )
        solids.append(with_mass(post, _item_mass(c, name) + 2 * csk.mass(size)))
    pins = _rod_pins(arm, L, fork=False)
    return Build(solids + pins.solids, items + pins.items)


def motor_solids(arm: Arm, name: str, part: Part, label: str) -> list[Solid]:
    """A catalog motor as solids: a GIM's housing and boss behind its output
    face, or a servo's box with the horn along `axis`."""
    c = cat.load()
    motor = c.motors[arm.motors[name].part]
    sign = -1.0 if part.axis.startswith("-") else 1.0
    axis = part.axis.lstrip("-")
    k = "xyz".index(axis)
    direction = tuple(sign if i == k else 0.0 for i in range(3))

    def behind(distance: float) -> Vec:
        return tuple(part.at[i] - direction[i] * distance for i in range(3))  # type: ignore[return-value]

    if motor.housing:
        assert motor.boss
        (d, length), (bd, bh) = motor.housing, motor.boss
        boss = Solid(
            f"{label} boss",
            "cylinder",
            (bd / 2, bh, 0.0),
            behind(bh / 2),
            axis,
            "motor",
            1.0,
        )
        body = Solid(
            label,
            "cylinder",
            (d / 2, length, 0.0),
            behind(bh + length / 2),
            axis,
            "motor",
            1.0,
        )
        share = boss.volume / (boss.volume + body.volume)
        return [
            with_mass(boss, motor.mass * share),
            with_mass(body, motor.mass * (1 - share)),
        ]
    assert motor.body and k, "a servo's horn points across the link, not along it"
    length, width, height = motor.body
    size = [length, width, width]
    size[k] = height
    box = Solid(
        label, "box", (size[0], size[1], size[2]), behind(height / 2), "x", "motor", 1.0
    )
    return [with_mass(box, motor.mass)]


def shoulder_motors(arm: Arm) -> Build:
    """The lift and elbow motors and the bent U they hang from, in the turret's
    frame (its end is the lift axis)."""
    L = layout(arm)
    c = cat.load()
    gim = c.motors["gim8108"]
    assert gim.boss
    turret = arm.links["turret"]
    axis_at = turret.end
    motor_name = next(j.motor for j in arm.joints if j.link == "upper_arm")
    lift = Part((axis_at[0], L.lift_face, axis_at[2]), motor=motor_name, axis="-y")
    elbow = Part((axis_at[0], L.elbow_face, axis_at[2]), motor=motor_name, axis="y")
    solids = motor_solids(arm, motor_name, lift, "lift_motor") + motor_solids(
        arm, motor_name, elbow, "elbow_motor"
    )
    bent = _density(arm, c.sheets[arm.arm.bend_sheet].material)
    side, base = side_sheet(arm, L), base_sheet(arm, L)
    solids.append(
        _sheet(
            "side+",
            Placed(
                side, "XZ", L.lift_face + gim.boss[1] - L.tb, (axis_at[0], axis_at[2])
            ),
            bent,
        )
    )
    solids.append(
        _sheet(
            "side-",
            Placed(side, "XZ", L.elbow_face - gim.boss[1], (axis_at[0], axis_at[2])),
            bent,
        )
    )
    solids.append(_sheet("base", Placed(base, "XY", L.base_z, (axis_at[0], 0.0)), bent))
    assert gim.housing_holes
    housing_bolt = cat.pick(c.bolts["m3"].lengths, L.tb + 0.6 * gim.housing_holes.depth)
    items = [
        bolt_item(
            "m3",
            housing_bolt,
            2 * gim.housing_holes.count,
            "turret sides to the GIM housings",
        ),
        bolt_item("m3", L.pan_bolt, 6, "turret base to the pan motor"),
    ]
    solids.append(_hardware("hardware", (axis_at[0], 0.0, L.base_z), items, arm))
    return Build(solids, items)
