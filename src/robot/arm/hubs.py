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
from robot.arm.sheet import Hole, Placed, Sheet, circle_holes
from robot.arm.solid import Item, Solid, lump, with_mass
from robot.arm.spec import Arm, Hub, Part, Vec

DISC = 0.048  # a hub disc on a GIM boss: inside the Ø52 boss hole, over the Ø25 bolts
BOSS_HOLE = 0.052
EAR_CIRCLE = (
    0.036  # the lift ear bolts to its hub disc on this circle, outside the boss bolts
)
CRANK_DISC = (
    "al6061_3_16"  # the disc behind the -y crank; its thickness mirrors the motors
)
RING_BEARING = "6808"  # the +y crank ring turns on the lift hub's journal in this
BRIDGE = (
    0.042,
    (195.0, 225.0),
)  # the crank bridge standoffs: radius, angles from the forearm
CORE_HEIGHT = 0.05  # the elbow core's z extent
ROLL_SPACER = 0.015  # between the roll axle's bearings
EDGE_TURN = 2.0  # mm of clearance the fork ears keep from the upper-arm tube


def mm(*v: float) -> tuple[float, ...]:
    return tuple(x / 1000 for x in v)


def pt(u: float, v: float) -> tuple[float, float]:
    return (u / 1000, v / 1000)


@dataclass(frozen=True)
class Layout:
    """Every derived size the hubs share, metres; see `layout`."""

    t: float  # the flat sheet
    tb: float  # the bent sheet
    outer: float  # tube radius
    inner: float  # tube bore radius
    wall: float
    blade_h: float  # the blade's height inside the tube
    tongue: float  # the blade's half width where it carries the pin
    bolt_u: tuple[float, ...]  # tube bolts, from the pivot along the tube
    tube_spacer: float
    tube_bolt: float
    yoke_spacer: float
    yoke_bolt: float
    fork_spacer: float  # blade face to a fork ear's inner face
    fork_inner: float  # a fork ear's inner face, |y|
    core_bolt: float
    pin_shoulder: float  # the elbow pin
    rod_y: float  # the -y rod's plane; the +y rod mirrors it
    crank_y: float  # the -y crank plate's face toward the arm
    crank_disc: float  # the disc behind the crank, its thickness
    ring_y: float  # the +y crank ring's face toward the arm
    bridge: float  # the standoff length tying crank and ring
    lift_face: float  # +y: the lift motor's boss face
    elbow_face: float  # -y: the elbow motor's boss face, mirrored
    core_x: tuple[float, float]  # the elbow core along the forearm
    axle_x: tuple[float, float]  # the roll bearings' centres along the forearm
    boss_bolt: float  # through an ear and a disc into a GIM boss
    pan_bolt: float  # through the turret base into the pan motor's boss
    base_z: float  # the turret base plate's lower face, turret frame
    side_top: float  # the turret side plates' top above the lift axis
    side_half: float  # half their width along x


def layout(arm: Arm) -> Layout:
    c, g, tube = cat.load(), arm.arm, arm.tube
    flat, bent = c.sheets[g.sheet], c.sheets[g.bend_sheet]
    t, tb = flat.thickness, bent.thickness
    outer, wall = tube.outer / 2, tube.wall
    inner = outer - wall
    m3, m6 = c.bolts["m3"], c.bolts["m6"]
    s8, b688 = c.shoulder_bolts["s8"], c.bearings["688"]
    shim = c.shims["s8"].thickness
    ball = c.rod_ends["phs6"].ball_width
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

    # Fork ears clear the upper-arm tube as the elbow folds, so they sit at
    # least EDGE_TURN outside it; the spacer on the pin sets that.
    fork_spacer = cat.pick(c.spacers["m8"].lengths, outer + EDGE_TURN / 1000 - t / 2)
    fork_inner = t / 2 + fork_spacer
    core_bolt = cat.pick(m3.lengths, 2 * t + 2 * fork_inner + m3.nyloc)
    pin_stack = 2 * b688.width + 2 * fork_spacer + t + shim
    pin_shoulder = cat.pick(s8.lengths, pin_stack, at_least=False)
    # The stack overhangs the shoulder; a jam nut must still sit on full thread.
    assert pin_stack - pin_shoulder + m6.thin_nut <= s8.thread_length

    # The rod ends ride outboard of the fork ears, so the rods' planes are set
    # at the elbow. At the shoulder the motors sit symmetric: the lift motor's
    # boss on a spool of four discs over the +y ear (the outer three the
    # journal of the +y crank ring), the elbow motor's on the -y crank and a
    # thinner disc. The crank's rod end then lands within 0.2 mm of the rod's
    # plane, which a rod end's misalignment swallows.
    rod_y = -(fork_inner + t + shim + ball / 2)
    lift_face = outer + 5 * t
    elbow_face = -lift_face
    crank_disc = c.sheets[CRANK_DISC].thickness
    crank_y = elbow_face + crank_disc + t
    assert abs(crank_y - (rod_y - ball / 2 - shim)) < 0.0003
    bridge = cat.pick(c.standoffs["m6"].lengths, -2 * crank_y)
    ring_y = bridge + crank_y
    ring_bearing = c.bearings[RING_BEARING]
    assert outer + 2 * t <= ring_y and ring_y + ring_bearing.width <= lift_face

    head = s8.head[1]
    core_start = tongue + 2 / 1000  # past the blade tip's sweep
    first = core_start + head + shim + b688.width / 2
    axle_x = (first, first + b688.width + ROLL_SPACER)
    core_end = axle_x[1] + b688.width / 2 + ROLL_SPACER
    assert core_end <= g.socket - 0.02, "no room for the forearm hub"

    depth = gim.output_holes.depth
    boss_bolt = cat.pick(m3.lengths, t + crank_disc + 0.6 * depth)
    assert boss_bolt <= t + crank_disc + depth
    pan_bolt = cat.pick(m3.lengths, tb + 0.6 * depth)
    assert pan_bolt <= tb + depth

    pan = next(p for p in arm.links["turret"].parts if p.motor)
    assert gim.housing
    side_top = gim.housing[0] / 2 + 0.0065  # the side plate clears the housing
    return Layout(
        t, tb, outer, inner, wall, blade_h, tongue, bolt_u,
        tube_spacer, tube_bolt, yoke_spacer, yoke_bolt,
        fork_spacer, fork_inner, core_bolt, pin_shoulder,
        rod_y, crank_y, crank_disc, ring_y, bridge, lift_face, elbow_face,
        (core_start, core_end), axle_x,
        boss_bolt, pan_bolt, pan.at[2], side_top, side_top,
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
    if kind == "rod_end":
        return c.rod_ends[rest.split()[0]].mass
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


def ear_sheet(arm: Arm, L: Layout) -> Sheet:
    """A lift ear: the plate the lift motor bolts to, one each side of the tube."""
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.sheet]
    m3 = c.bolts["m3"]
    gim = c.motors["gim8108"]
    assert gim.output_holes
    end = L.bolt_u[-1] + 0.008
    outline = (  # ±24 and -26 about the axis: 4 mm round the Ø36 bolt circle
        pt(-26, -24),
        pt(40, -24),
        (end, -0.012),
        (end, 0.012),
        pt(40, 24),
        pt(-26, 24),
    )
    # The spool's boss bolts are tightened through the ear: their heads sit in
    # these pockets. The ear itself bolts to the first disc on a wider circle.
    holes = (
        circle_holes(
            gim.output_holes.count,
            gim.output_holes.circle,
            m3.head[0] + 0.001,
            "plain",
            "boss bolt heads pass",
        )
        + circle_holes(
            gim.output_holes.count, EAR_CIRCLE, m3.clearance, note="M3 to the hub disc"
        )
        + _tube_holes(L, c)
        + (Hole((g.anchor, 0.0), m3.clearance, "clearance", "spring anchor"),)
    )
    return Sheet("lift_ear", g.sheet, sheet.thickness, arm.materials[sheet.material].density, outline, 0.005, holes=holes,
                 note="two per arm; the +y one carries the lift motor on the disc spool")  # fmt: skip


def _boss_holes(c: cat.Catalog) -> tuple[Hole, ...]:
    gim = c.motors["gim8108"]
    assert gim.output_holes
    return circle_holes(
        gim.output_holes.count,
        gim.output_holes.circle,
        c.bolts["m3"].clearance,
        note="GIM boss",
    )


def ear_disc_sheet(arm: Arm, L: Layout) -> Sheet:
    """The first disc of the lift hub's spool: the ear bolts to it."""
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.sheet]
    gim = c.motors["gim8108"]
    assert gim.output_holes
    holes = _boss_holes(c) + circle_holes(
        gim.output_holes.count,
        EAR_CIRCLE,
        c.bolts["m3"].tap_drill,
        "tap",
        "M3 tapped: lift ear",
    )
    return Sheet("ear_disc", g.sheet, sheet.thickness, arm.materials[sheet.material].density, disc=DISC, holes=holes,
                 note="lift hub spool, first disc: the ear bolts to it, the boss bolts pass")  # fmt: skip


def journal_sheet(arm: Arm, L: Layout) -> Sheet:
    """The three discs the +y crank ring's bearing rides on."""
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.sheet]
    bore = c.bearings[RING_BEARING].bore
    return Sheet("journal_disc", g.sheet, sheet.thickness, arm.materials[sheet.material].density, disc=bore,
                 holes=_boss_holes(c), note=f"lift hub spool, three stacked: the {RING_BEARING}'s journal; "
                 "cut to size, the inner race slides on")  # fmt: skip


def crank_disc_sheet(arm: Arm, L: Layout) -> Sheet:
    """The disc behind the -y crank, thinner so the two motors mirror."""
    c = cat.load()
    sheet = c.sheets[CRANK_DISC]
    return Sheet("crank_disc", CRANK_DISC, sheet.thickness, arm.materials[sheet.material].density, disc=DISC,
                 holes=_boss_holes(c), note="between the crank and the elbow motor's boss")  # fmt: skip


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
    crank = next(j.drive for j in arm.joints if j.drive)
    assert crank
    x0, x1 = L.core_x
    r = crank.crank
    outline = (
        (-r - 0.01, -0.01), pt(-20, -18), (x0 - 0.004, -0.025), (x1 + 0.002, -0.025),
        (x1 + 0.002, 0.025), (x0 - 0.004, 0.025), pt(-20, 18), (-r - 0.01, 0.01),
    )  # fmt: skip
    bolts = tuple(
        Hole((u, v), m3.clearance, "clearance", "core bolt")
        for u in (x0 + 0.01, x1 - 0.01)
        for v in (-0.018, 0.018)
    )
    holes = (
        Hole((0.0, 0.0), c.seat(sheet, b), "seat", "ream 16 H7, 688"),
        Hole((-r, 0.0), m5.tap_drill, "tap", "M5 tapped: rod-end pin"),
    ) + bolts
    return Sheet("fork_ear", g.sheet, sheet.thickness, arm.materials[sheet.material].density, outline, 0.004, holes=holes,
                 note="elbow hub ear, one each side; its tail is the rod lug")  # fmt: skip


def _crank_outline(
    arm: Arm,
) -> tuple[tuple[tuple[float, float], ...], tuple[Hole, ...]]:
    """The crank plates' shape: the rod pin behind, the spring anchor ahead,
    and a lobe below the pin for the bridge standoffs, which the arm never
    sweeps over the elbow's range."""
    c = cat.load()
    g = arm.arm
    m5, m6 = c.bolts["m5"], c.bolts["m6"]
    drive = next(j.drive for j in arm.joints if j.drive)
    assert drive
    r, a = drive.crank, g.anchor
    # ±32 mm about the axis leaves a 6 mm wall round the ring's 52 mm seat.
    outline = (
        (-r - 0.01, -0.01), pt(-48, -36), pt(-20, -36), pt(24, -32), (a + 0.01, -0.01),
        (a + 0.01, 0.01), pt(24, 32), pt(-24, 32), (-r - 0.01, 0.01),
    )  # fmt: skip
    radius, angles = BRIDGE
    bridge = tuple(
        Hole(
            (
                radius * math.cos(math.radians(phi)),
                radius * math.sin(math.radians(phi)),
            ),
            m6.clearance,
            "clearance",
            "M6 bridge standoff",
        )
        for phi in angles
    )
    holes = (Hole((-r, 0.0), m5.tap_drill, "tap", "M5 tapped: rod-end pin"),) + bridge
    return outline, holes


def crank_sheet(arm: Arm, L: Layout) -> Sheet:
    """The -y crank: bolted to the elbow motor, with the spring anchor."""
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.sheet]
    outline, holes = _crank_outline(arm)
    holes += _boss_holes(c) + (
        Hole((g.anchor, 0.0), c.bolts["m3"].clearance, "clearance", "spring anchor"),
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
    w, top = L.side_half, L.side_top
    bottom = -(g.shoulder_height - L.base_z - L.tb)
    outline = ((-w, bottom), (w, bottom), (w, top), (-w, top))
    holes = (Hole((0.0, 0.0), BOSS_HOLE, "plain", "GIM boss passes"),) + circle_holes(
        gim.housing_holes.count,
        gim.housing_holes.circle,
        m3.clearance,
        note="GIM housing",
        start=math.pi / 8,
    )
    return Sheet("turret_side", g.bend_sheet, sheet.thickness, arm.materials[sheet.material].density, outline,
                 (0.0, 0.0, 0.008, 0.008), holes=holes, part_of="turret_u")  # fmt: skip


def base_sheet(arm: Arm, L: Layout) -> Sheet:
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.bend_sheet]
    m3 = c.bolts["m3"]
    gim = c.motors["gim8108"]
    assert gim.output_holes and gim.boss
    w = L.side_half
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
    leg = s_hi - s_lo - tb  # flat leg: inside height less the bend's own corner
    width = (b_hi - b_lo) - 2 * tb  # inside width
    allowance = math.pi / 2 * (tb + sheet.k_factor * tb)
    w = L.side_half
    u1 = leg
    u2 = u1 + allowance
    u3 = u2 + width
    u4 = u3 + allowance
    total = u4 + leg
    outline = ((0.0, -w), (total, -w), (total, w), (0.0, w))
    # Holes: the -y side's, the base's, the +y side's, each in flat-pattern u.
    axis_v = -s_lo  # the lift axis above the base top, along the leg
    holes = []
    for hole in side.holes:
        holes.append(
            Hole(
                (u1 - axis_v - hole.at[1], hole.at[0]),
                hole.diameter,
                hole.kind,
                hole.note,
            )
        )
        holes.append(
            Hole(
                (u4 + axis_v + hole.at[1], hole.at[0]),
                hole.diameter,
                hole.kind,
                hole.note,
            )
        )
    pan_u = u2 + (0.0 - (b_lo + tb))
    for hole in base.holes:
        holes.append(
            Hole((pan_u + hole.at[1], hole.at[0]), hole.diameter, hole.kind, hole.note)
        )
    bends = (
        ((u1, -w), (u1, w)),
        ((u2, -w), (u2, w)),
        ((u3, -w), (u3, w)),
        ((u4, -w), (u4, w)),
    )
    return Sheet("turret_u", g.bend_sheet, sheet.thickness, arm.materials[sheet.material].density, outline, 0.008,
                 holes=tuple(holes), bends=bends,
                 note=f"bend up 90° at the BEND lines, inside radius {tb * 1000:.1f} mm, K 0.44; legs toward +v")  # fmt: skip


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


def tooling(arm: Arm) -> list[Sheet]:
    L = layout(arm)
    return [jig_sheet(arm, L), turret_flat(arm, L)]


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

    if hub.kind in ("shoulder", "tongue"):
        blade = blade_sheet(arm, L)
        solids.append(_sheet("blade", _placed(blade, x0, inward, -t / 2), alu))
        tube_clamp(L.tube_spacer, L.tube_bolt, 6)
        if hub.kind == "shoulder":
            ear = ear_sheet(arm, L)
            for side, name in ((1, "ear+"), (-1, "ear-")):
                y_lo = R if side > 0 else -R - t
                solids.append(_sheet(name, _placed(ear, x0, inward, y_lo), alu))
            # The spool: the ear disc, then the journal discs up to the boss.
            solids.append(
                _sheet(
                    "ear_disc", _placed(ear_disc_sheet(arm, L), x0, inward, R + t), alu
                )
            )
            journal = journal_sheet(arm, L)
            for i, y_lo in enumerate((R + 2 * t, R + 3 * t, R + 4 * t)):
                solids.append(
                    _sheet(f"journal{i}", _placed(journal, x0, inward, y_lo), alu)
                )
            gim = c.motors["gim8108"]
            assert gim.output_holes
            depth = gim.output_holes.depth
            spool = cat.pick(c.bolts["m3"].lengths, 4 * t + 0.6 * depth)
            assert spool <= 4 * t + depth
            items.append(bolt_item("m3", spool, 6, where + " spool to the lift motor"))
            ear_bolt = cat.pick(c.bolts["m3"].lengths, t + 0.8 * t)
            items.append(bolt_item("m3", ear_bolt, 6, where + " ear to the spool"))
        else:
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
            ((x_lo + x_hi) / 2, 0.0, 0.0),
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
        s6 = c.shoulder_bolts["s6"]
        rod_pin = cat.pick(
            s6.lengths, c.rod_ends["phs6"].ball_width + 2 * c.shims["s6"].thickness
        )
        rods = next(j.drive.rods for j in arm.joints if j.drive)
        items.append(
            Item(f"shoulder s6 x {rod_pin:.3f}", rods, where + " rod-end pins")
        )
        items.append(Item("shim s6", 2 * rods, where))
        solids.append(_hardware("hardware", ((x_lo + x_hi) / 2, 0.0, 0.0), items, arm))
    else:
        raise ValueError(hub.kind)
    return Build(solids, items)


def crank(arm: Arm) -> Build:
    """The elbow crank in its body frame: origin on the lift axis in the -y
    rod's plane, x along the forearm. The -y plate and its disc sit toward
    the elbow motor, the rod end toward the arm; with two rods the +y ring
    mirrors it on the lift hub's journal and the bridge ties them."""
    L = layout(arm)
    c = cat.load()
    alu = _density(arm, "aluminium")
    drive = next(j.drive for j in arm.joints if j.drive)
    assert drive
    y_plate = L.crank_y - L.rod_y  # the plate's face toward the arm, crank frame
    solids = [
        _sheet("crank", Placed(crank_sheet(arm, L), "XZ", y_plate - L.t), alu),
        _sheet(
            "disc",
            Placed(crank_disc_sheet(arm, L), "XZ", y_plate - L.t - L.crank_disc),
            alu,
        ),
    ]
    items = [bolt_item("m3", L.boss_bolt, 6, "crank to the elbow motor")]
    s6 = c.shoulder_bolts["s6"]
    rod_pin = cat.pick(
        s6.lengths, c.rod_ends["phs6"].ball_width + 2 * c.shims["s6"].thickness
    )
    items.append(Item(f"shoulder s6 x {rod_pin:.3f}", drive.rods, "crank rod-end pins"))
    items.append(Item("shim s6", 2 * drive.rods, "crank"))
    if drive.rods == 2:
        solids.append(
            _sheet("ring", Placed(ring_sheet(arm, L), "XZ", L.ring_y - L.rod_y), alu)
        )
        items.append(
            Item(f"bearing {RING_BEARING}", 1, "crank ring on the lift hub's journal")
        )
        items.append(Item(f"standoff m6 x {L.bridge:.3f}", 2, "crank bridge"))
        m6 = c.bolts["m6"]
        items.append(
            bolt_item("m6", cat.pick(m6.lengths, L.t + 0.005), 4, "crank bridge")
        )
    solids.append(_hardware("hardware", (0.0, y_plate - L.t, 0.0), items, arm))
    return Build(solids, items)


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
