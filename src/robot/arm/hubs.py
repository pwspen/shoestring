"""How each tube end and the elbow are built from sheet and bought parts.
See hardware/arm.md and hardware/roll.md for the assembly rules.

`Layout` works every shared size out once from the catalog and arm.toml (the
pin stacks, the rod's plane, where the shoulder motors sit); the builders then
return a hub's solids in its link's frame and the bill-of-materials lines.
Sheet outlines are in a hub's local plane: u along the tube away from the
pivot, v up, metres.
"""

import math
from dataclasses import dataclass, replace

from robot.arm import catalog as cat
from robot.arm.sheet import Hole, Placed, Point, Sheet, circle_holes, wrap
from robot.arm.solid import Fastener, Item, Solid, lump, with_mass
from robot.arm.spec import Arm, Hub, Part, SpecError, Vec

DISC = 0.048  # a hub disc on a GIM boss: inside the Ø52 boss hole, over the Ø25 bolts
BOSS_HOLE = 0.052
RING_BEARING = "6808"  # the +y crank ring turns on the lift hub's journal in this


def mm(*v: float) -> tuple[float, ...]:
    return tuple(x / 1000 for x in v)


def pt(u: float, v: float) -> tuple[float, float]:
    return (u / 1000, v / 1000)


@dataclass(frozen=True)
class CrushSleeve:
    """One square-ended cut across a tube bore."""

    length: float
    available: float


def crush_sleeve(arm: Arm, inner: float) -> CrushSleeve:
    outer, bore = arm.drive.rod
    if not cat.load().bolts["m3"].diameter < bore < outer < 2 * inner:
        raise SpecError("rod stock must clear M3 and fit inside the tube")
    chord = math.sqrt((2 * inner) ** 2 - outer**2)
    length = arm.arm.clamp_sleeve
    if not 0 <= chord - length <= arm.tube.crush_gap:
        raise SpecError(f"crush sleeve does not fit {chord * 1000:.3f} mm chord")
    return CrushSleeve(length, chord)


@dataclass(frozen=True)
class TubeClamp:
    """A row of through-bolts clamping sheet to both tangents of a tube."""

    start: float  # cut end relative to the pivot
    stations: tuple[float, ...]
    head_face: float  # +y face under the head
    bolt: float
    support: CrushSleeve
    tapped: bool = False

    def engagement(self, radius: float) -> float:
        """Nominal penetration into the far strap, before thread runout."""
        return self.bolt - self.head_face - radius

    def holes(self) -> tuple[Hole, ...]:
        diameter = cat.load().bolts["m3"].clearance
        return tuple(
            Hole((u, 0.0), diameter, "clearance", "M3 tube clamp")
            for u in self.stations
        )

    def items(self, where: str) -> list[Item]:
        n = len(self.stations)
        items = [bolt_item("m3", self.bolt, n, where)]
        if not self.tapped:
            items.append(Fastener("nut m3 nyloc", n, where))
        return items


@dataclass(frozen=True)
class Layout:
    """Shared hub dimensions in metres and the discs that set the motor spacing."""

    t: float  # the flat sheet
    tb: float  # the bent sheet
    outer: float  # tube radius
    inner: float  # tube bore radius
    shoulder: TubeClamp
    end_clamp: TubeClamp  # wrist and standard elbow drilling
    elbow_clamp: TubeClamp
    fork_inner: float  # a fork ear's inner face, |y|
    core_bolt: float
    rod_y: float  # the -y rod's plane; the +y rod mirrors it
    crank_y: float  # the -y crank plate's face toward the arm
    fork_planes: tuple[float, float]  # |y| of the two outboard balls
    outer_rod_y: float  # the -y outer rod
    ring_y: float  # the +y crank ring's face toward the arm
    bridge: float  # the standoff length tying crank and ring
    lift_face: float  # +y: the lift motor's boss face
    elbow_face: float  # -y: the elbow motor's boss face
    core_x: tuple[float, float]  # the elbow core along the forearm
    axle_x: tuple[float, float]  # the roll bearings' centres along the forearm
    journals: tuple[Sheet, ...]
    crank_discs: tuple[Sheet, ...]
    base_z: float  # the turret base plate's lower face, turret frame
    side_half: float  # motor mount radius at the top of each turret side
    fillet_centre: Point  # right leg blend in x,z about the lift axis, left mirrored


def layout(arm: Arm) -> Layout:
    c, g, tube = cat.load(), arm.arm, arm.tube
    flat, bent = c.sheets[g.sheet], c.sheets[g.bend_sheet]
    t, tb = flat.thickness, bent.thickness
    outer, wall = tube.outer / 2, tube.wall
    inner = outer - wall
    m3 = c.bolts["m3"]
    b688 = c.bearings["688"]
    ball = c.rod_ends["pos6"].ball_width
    gim = c.motors["gim8108"]
    assert gim.boss and gim.output_holes

    n = 3
    bolt_u = tuple(g.bracket + g.clamp * (2 * i + 1) / (2 * n) for i in range(n))

    full = crush_sleeve(arm, inner)

    def clamp(
        start: float, stations: tuple[float, ...], *, lift: bool = False
    ) -> TubeClamp:
        head_face = outer + (2 * t if lift else t)
        grip = head_face + outer + t
        if lift:
            # Keep the rear face clear for the crank cable. One diameter is
            # a geometric screen only. Verify usable threads before preload.
            bolt = cat.pick(m3.lengths, grip, at_least=False)
            tapped = TubeClamp(start, stations, head_face, bolt, full, tapped=True)
            if tapped.engagement(outer) < m3.diameter:
                raise SpecError("insufficient shoulder strap engagement")
            if outer + t + arm.balance.cable_radius >= abs(arm.balance.crank.lane):
                raise SpecError("shoulder strap fouls crank cable")
            return tapped
        return TubeClamp(
            start, stations, head_face, cat.pick(m3.lengths, grip + m3.nyloc), full
        )

    end_clamp = clamp(g.bracket, bolt_u)
    pitch = g.clamp / n
    elbow_clamp = end_clamp
    if not arm.arm.elbow_stops:
        start = b688.bore / 2 + g.axle_gap
        first = g.first_bolt
        if g.axle_gap <= 0 or first - start < g.edge:
            raise SpecError(
                "elbow tube must clear the shaft and retain the first bolt land"
            )
        elbow_clamp = clamp(start, tuple(first + i * pitch for i in range(n)))
    near = g.lift_anchor - pitch
    shoulder = clamp(-near - pitch / 2, (-near, near, g.lift_anchor), lift=True)
    journal_r = c.bearings[RING_BEARING].bore / 2
    if near - m3.nut[0] / math.sqrt(3) < journal_r + 0.0005:
        raise SpecError("the shoulder bolt row runs into the lift journal")
    if not 0 <= g.sink < t / 2:
        raise SpecError("invalid crank counterbore depth")

    # Metal sleeves set fork spacing. Tap the far ear to keep fasteners
    # inside the two rod paths and leave at least 1.5 diameters engaged.
    fork_inner = g.core_sleeve / 2
    if fork_inner <= outer + t or b688.width > t:
        raise SpecError("fork cannot clear fixed ears or house bearings")
    if g.elbow_span <= 2 * (fork_inner + t) or g.retainer_od < b688.bore:
        raise SpecError("elbow axle envelope must include both retainers")
    grip = 2 * fork_inner + t
    core_bolt = cat.pick(m3.lengths, grip + 1.5 * m3.diameter)
    if core_bolt > grip + t:
        raise SpecError("core screw protrudes beyond tapped ear")

    # The shoulder plates straddle the two rod planes. Both planes have
    # to pass OUTSIDE the elbow through-pin at their respective dead centres.
    d = arm.drive
    bridge = d.bridge
    ring_y = bridge / 2
    crank_y = -ring_y
    rod_y = crank_y + d.crank_stacks[0][0] + ball / 2
    outer_rod_y = crank_y - t - d.crank_stacks[1][0] - ball / 2
    fork_planes = tuple(fork_inner + t + stack[0] + ball / 2 for stack in d.fork_stacks)
    if max(abs(rod_y + fork_planes[0]), abs(outer_rod_y + fork_planes[1])) > 0.00025:
        raise ValueError("rod-end planes differ by more than 0.25 mm")
    journals = _discs(arm, journal=True)
    crank_discs = _discs(arm, journal=False)
    lift_face = shoulder.head_face + sum(s.thickness for s in journals)
    elbow_face = crank_y - t - sum(s.thickness for s in crank_discs)
    # The flat pattern accounts for the small offset between stock stacks.
    if not math.isclose(lift_face + d.face_offset, -elbow_face, abs_tol=1e-9):
        raise SpecError(
            "shoulder disc stacks must match the specified motor face offset"
        )
    ring_bearing = c.bearings[RING_BEARING]
    assert shoulder.head_face <= ring_y
    assert ring_y + ring_bearing.width <= lift_face

    stock = c.roll
    if arm.hollow:
        axle_x = g.roll_bearings
        core_start, core_end = g.roll_core
        if (
            not core_start + g.edge
            < axle_x[0] - t / 2
            < axle_x[0] + t / 2
            < axle_x[1] - t / 2
            < axle_x[1] + t / 2
            < core_end - g.edge
        ):
            raise SpecError("roll plates need clearance between fork ties")
    elif arm.rear.active:
        axle_x = arm.rear.bearings
        # Put the cross ties just inside the two bearing plates.
        inset = t / 2 + g.edge
        core_start, core_end = axle_x[0] + inset, axle_x[1] - inset
    else:
        front = g.socket - stock.register[1]
        core_start = front - stock.shaft + stock.hub[1] + g.roll_shims[0]
        core_end = front - stock.hub[1] - g.roll_shims[1]
        half = stock.block[1] / 2
        axle_x = (core_start + half, core_end - half)
        if (
            core_end - core_start <= 2 * (2 * half + t)
            or stock.block[0] + g.roll_fit > 2 * fork_inner
        ):
            raise SpecError("roll bearing stack does not fit fork")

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
        t, tb, outer, inner, shoulder, end_clamp, elbow_clamp, fork_inner, core_bolt,
        rod_y, crank_y, (fork_planes[0],fork_planes[1]), outer_rod_y, ring_y, bridge, lift_face, elbow_face,
        (core_start, core_end), axle_x,
        journals, crank_discs, pan.at[2], side_half, (x, z),
    )  # fmt: skip


@dataclass
class Build:
    solids: list[Solid]
    items: list[Item]
    cross_holes: tuple[tuple[float, float, float], ...] = ()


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
    if kind == "spacer":  # "spacer m8 x 0.015"
        key, length = rest.split(" x ")
        s = c.spacers[key]
        return 2700 * math.pi / 4 * (s.outer**2 - s.bore**2) * float(length)
    if kind == "nut":  # "nut m3 nyloc"
        bolt = c.bolts[rest.split()[0]]
        return 7850 * bolt.nut[0] ** 2 * bolt.nyloc * 0.6
    if kind == "shim":
        shim = c.shims[rest]
        return 7850 * math.pi / 4 * (shim.outer**2 - shim.bore**2) * shim.thickness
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


def bolt_item(key: str, length: float, qty: int, where: str) -> Fastener:
    return Fastener(f"bolt {key} x {length:.3f}", qty, where)


def radial(r: float, degrees: float, offset: float = 0) -> Point:
    """Radius and tangential offset in a stop's working plane."""
    a = math.radians(degrees)
    return r * math.cos(a) - offset * math.sin(a), r * math.sin(a) + offset * math.cos(
        a
    )


def elbow_faces(arm: Arm) -> tuple[float, float]:
    low, high = arm.joints[arm.index["elbow_flex"]].range
    return (90 + arm.stops.elbow_half - low, 90 - arm.stops.elbow_half - high)


def elbow_sheet(arm: Arm, L: Layout) -> Sheet:
    """Identical tangent ears, match-reamed together on the pivot axis."""
    c, g = cat.load(), arm.arm
    sheet = c.sheets[g.sheet]
    pilot = c.bearings["688"].bore - sheet.seat_undersize
    holes = (
        Hole((0.0, 0.0), pilot, "seat", "elbow axle pilot, fit pending"),
        *L.elbow_clamp.holes(),
    )
    if not arm.arm.elbow_stops:
        return Sheet(
            "elbow_ear",
            g.sheet,
            sheet.thickness,
            arm.materials[sheet.material].density,
            # Tangents from a tube-diameter boss to the last bolt pad.
            *wrap(holes, g.edge, lands=((holes[0].at, L.outer),)),
            holes=holes,
        )

    # The ear is turned over about its local vertical when placed.
    top, bottom = elbow_faces(arm)
    inner, outer = arm.stops.elbow
    end = L.elbow_clamp.stations[-1] + g.edge
    neck = L.elbow_clamp.stations[0]

    def face(r: float, a: float) -> Point:
        x, z = radial(r, a)
        return -x, z

    outline = (
        face(outer, bottom),
        (neck, -g.edge),
        (end, -g.edge),
        (end, g.edge),
        (neck, g.edge),
        face(outer, top),
        face(inner, top),
        (-g.edge, g.edge),
        (-g.edge, -g.edge),
        face(inner, bottom),
    )
    for angle, sign in ((top, -1), (bottom, 1)):
        outline = _pocket(
            arm,
            outline,
            180 - angle,
            arm.stops.elbow,
            -sign,
            thickness=arm.stops.elbow_pad,
        )
    return Sheet(
        "elbow_ear",
        g.sheet,
        sheet.thickness,
        arm.materials[sheet.material].density,
        outline,
        holes=holes,
        note="match ream together after axle selection",
    )


def plate_sheet(arm: Arm, L: Layout) -> Sheet:
    """The lift plate bears on the motor-side strap and the journal."""
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.sheet]
    # Wrap around the journal contact patch without cutting it out.
    journal = Hole((0.0, 0.0), c.bearings[RING_BEARING].bore)
    holes = _boss_holes(c) + L.shoulder.holes()
    return Sheet("shoulder_plate", g.sheet, sheet.thickness, arm.materials[sheet.material].density, *wrap((*holes, journal), g.edge),
                 holes=holes, note="lift journal carrier, screw heads inside strap")  # fmt: skip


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


def _boss_items(grip: float, where: str) -> list[Item]:
    """The boss screws: measured from under the head, at least one
    diameter engaged and a millimetre short of the bottom of the boss."""
    c = cat.load()
    holes = c.motors["gim8108"].output_holes
    assert holes
    key = holes.thread
    bolt = c.bolts[key]
    length = cat.pick(bolt.lengths, grip + bolt.diameter)
    if length > grip + holes.depth - 0.001 + 1e-9:
        raise SpecError(f"{where}: no stock bolt clears the bottom of the boss")
    return [bolt_item(key, length, holes.count, where)]


def strap_sheet(arm: Arm, clamp: TubeClamp, name: str, *, lift: bool = False) -> Sheet:
    """A flat tangent strap. Only the lift side encloses motor screw heads."""
    c, g = cat.load(), arm.arm
    sheet = c.sheets[g.sheet]
    holes = clamp.holes()
    outline = wrap(holes, g.edge)
    note = "flat against the tube"
    if lift:
        head, height = c.bolts["m3"].head
        if g.head_clearance <= head or sheet.thickness <= height:
            raise SpecError("lift screw heads do not fit inside the strap")
        for h in _boss_holes(c):
            x, z = h.at
            if abs(z) >= g.edge + head / 2:
                continue
            r = g.head_clearance / 2
            if (
                abs(z) + r >= g.edge
                or not clamp.stations[0] < x < clamp.stations[-1]
                or any(
                    math.dist(h.at, bolt.at) <= r + bolt.diameter / 2 for bolt in holes
                )
            ):
                raise SpecError("lift screw opening breaks through the strap")
            holes += (Hole(h.at, g.head_clearance, "plain", "lift screw head relief"),)
        note += ", +y side, clear the lift screw heads"
    elif clamp.tapped:
        holes = tuple(
            Hole(h.at, c.bolts["m3"].tap_drill, "tap", "M3 shoulder clamp")
            for h in holes
        )
        note += ", −y side, tap M3 through, HOLD preload pending thread strength"
    return Sheet(
        name,
        g.sheet,
        sheet.thickness,
        arm.materials[sheet.material].density,
        *outline,
        holes=holes,
        note=note,
    )


def yoke_sheet(arm: Arm, L: Layout) -> Sheet:
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.sheet]
    b = c.bearings["625"]
    end = L.end_clamp.stations[-1] + 0.008
    outline = (pt(-14, -14), (end, -0.014), (end, 0.014), pt(-14, 14))
    holes = (
        Hole((0.0, 0.0), c.seat(sheet, b), "seat", "ream 16 H7, 625"),
    ) + L.end_clamp.holes()
    if arm.hollow:
        # Pinch the two ears across the OD. All fasteners miss both walls.
        z = L.outer + c.bolts["m3"].head[0] / 2 + g.roll_fit
        holes = holes[:1] + tuple(
            Hole((u, side * z), c.bolts["m3"].clearance)
            for u, side in zip(L.end_clamp.stations, (1, -1, 1), strict=True)
        )
        outline, corners = wrap(holes, g.edge)
        return Sheet(
            "yoke_ear",
            g.sheet,
            L.t,
            arm.materials[sheet.material].density,
            outline,
            corners,
            holes=holes,
            note="HOLD external pinch, check ovality and slip",
        )
    return Sheet("yoke_ear", g.sheet, sheet.thickness, arm.materials[sheet.material].density, outline,
                 (0.014, 0.003, 0.003, 0.014), holes=holes, note="wrist pitch bearing, one each side")  # fmt: skip


def core_points(arm: Arm, L: Layout) -> tuple[Point, ...]:
    h = arm.links["elbow_hub"].end[2]
    return tuple((x, h + sign * arm.arm.roll_tie) for x in L.core_x for sign in (-1, 1))


def dog_holes(arm: Arm) -> tuple[Hole, ...]:
    a, b = arm.stops.elbow
    return tuple(
        Hole((0, r), cat.load().bolts["m3"].clearance, note="fork stop tie")
        for r in (a + arm.arm.edge, b - arm.arm.edge)
    )


def fork_sheet(arm: Arm, L: Layout, *, tapped: bool = False) -> Sheet:
    c, g = cat.load(), arm.arm
    sheet = c.sheets[g.sheet]
    b = c.bearings["688"]
    m3, m6 = c.bolts["m3"], c.bolts["m6"]
    bolts = tuple(
        Hole(p, m3.tap_drill, "tap", "M3 tapped: core bolt")
        if tapped
        else Hole(p, m3.clearance, "clearance", "core bolt")
        for p in core_points(arm, L)
    )
    holes = (
        Hole((0.0, 0.0), c.seat(sheet, b), "seat", "ream 16 H7, 688"),
        *(
            Hole(p, m6.clearance, "clearance", "M6 rod through-bolt")
            for p in arm.drive.pins
        ),
    )

    # Leave a land beyond the tabs even when the ties sit inboard.
    lands = ()
    if arm.rear.active:
        height = arm.links["elbow_hub"].end[2]
        lands = tuple(
            ((x, height + side * g.roll_tab / 2), g.edge)
            for x in L.axle_x
            for side in (-1, 1)
        )
    outline = wrap(holes + bolts, g.edge, lands=lands)
    if arm.arm.elbow_stops:
        holes += dog_holes(arm)
    holes += bolts
    slots = tuple(
        _slot(
            x + L.t / 2,
            arm.links["elbow_hub"].end[2],
            L.t + g.roll_fit,
            g.roll_tab + g.roll_fit,
        )
        for x in _plate_faces(arm, L)
    )
    return Sheet("fork_ear_tapped" if tapped else "fork_ear", g.sheet, sheet.thickness, arm.materials[sheet.material].density, *outline,
                 holes=holes, windows=slots,note="-y, tap four M3 core holes" if tapped else "+y, four M3 clearance holes")  # fmt: skip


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


def _crank_holes(arm: Arm) -> tuple[Hole, ...]:
    """The rod-end pins and bridge standoffs both crank plates carry."""
    c = cat.load()
    m5, m6 = c.bolts["m5"], c.bolts["m6"]
    holes = tuple(
        Hole(p, m5.tap_drill, "tap", "M5 tapped: rod-end pin") for p in arm.drive.pins
    )
    note = "M6 bridge standoff, countersink the outer face"
    pads = bridge_points(arm)
    bridge = tuple(Hole(p, m6.clearance, "clearance", note) for p in pads)
    return holes + bridge


def crank_sheet(arm: Arm, L: Layout) -> Sheet:
    """The -y crank: bolted to the elbow motor, with the spring anchor."""
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.sheet]
    anchor = Hole(
        (
            g.anchor * math.cos(math.radians(g.anchor_angle)),
            g.anchor * math.sin(math.radians(g.anchor_angle)),
        ),
        c.bolts["m3"].clearance,
        "clearance",
        "spring anchor",
    )
    holes = _crank_holes(arm) + _boss_holes(c, sunk=g.sink) + (anchor,)
    # Splice a radial striking face into the long tangent between the
    # spring eye and the B pin. Keep the original bearing and bolt lands.
    outline, corners = wrap(holes, g.edge)
    for i in range(1, len(outline)):
        x, z = outline[i - 1]
        if x > 0 and z > 0 and outline[i][1] - z > g.edge:
            break
    else:
        raise SpecError("crank eye leaves no tangent for the stop face")
    a, b = arm.stops.crank
    phase = arm.stops.crank_phase
    tab = (
        radial(a - g.edge, phase),
        radial(b, phase),
        radial(b, phase + arm.stops.crank_width),
    )
    outline = outline[:i] + tab + outline[i:]
    corners = corners[:i] + (0, 0, 0) + corners[i:]
    return Sheet("crank", g.sheet, sheet.thickness, arm.materials[sheet.material].density, outline,corners,
                 holes=holes, note="elbow motor crank, -y, parallel to the forearm")  # fmt: skip


def ring_sheet(arm: Arm, L: Layout) -> Sheet:
    """The +y crank: the same pins and bridge on a thin-section bearing round
    the lift hub's journal, tied to the -y crank by the bridge; no anchor."""
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.sheet]
    bearing = c.bearings[RING_BEARING]
    holes = _crank_holes(arm) + (
        Hole(
            (0.0, 0.0),
            c.seat(sheet, bearing),
            "seat",
            f"{RING_BEARING} seat: open to 52 H8 or bond",
        ),
    )
    return Sheet("crank_ring", g.sheet, sheet.thickness, arm.materials[sheet.material].density, *wrap(holes, g.edge),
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
        holes=holes + brace_holes(arm),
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


def jig_sheet(arm: Arm, clamp: TubeClamp, name: str) -> Sheet:
    """Register on the cut end, including when the clamp spans the pivot."""
    c, g = cat.load(), arm.arm
    sheet, bolt = c.sheets[g.sheet], c.bolts["m3"]
    margin = clamp.stations[0] - clamp.start
    hi = clamp.stations[-1] - clamp.start + margin
    outline = ((0.0, -0.015), (hi, -0.015), (hi, 0.015), (0.0, 0.015))
    holes = tuple(
        Hole((u - clamp.start, 0.0), bolt.diameter, "plain", "drill guide")
        for u in clamp.stations
    )
    return Sheet(
        name,
        g.sheet,
        sheet.thickness,
        arm.materials[sheet.material].density,
        outline,
        0.003,
        holes=holes,
        note=f"register u=0 on tube end, drill {bolt.diameter * 1000:g}, open to {bolt.clearance * 1000:g} mm",
    )


def tooling(arm: Arm) -> list[Sheet]:
    L = layout(arm)
    return [
        *([] if arm.hollow else [jig_sheet(arm, L.end_clamp, "tube_jig")]),
        jig_sheet(arm, L.shoulder, "shoulder_jig"),
        jig_sheet(arm, L.elbow_clamp, "elbow_jig"),
        turret_flat(arm, L),
        angle_flat(arm, False),
        angle_flat(arm, True),
    ]


def _placed(sheet: Sheet, x0: float, inward: float, y_lo: float) -> Placed:
    return Placed(sheet, "XZ", y_lo, (x0, 0.0), mirror=inward < 0)


def _density(arm: Arm, name: str) -> float:
    return arm.materials[name].density


def _m3_screw(prefix: str, seat: Vec, end: float, mass: float) -> list[Solid]:
    """Head and shank along y, including any unmodelled thread in the mass."""
    x, y, z = seat
    bolt = cat.load().bolts["m3"]
    diameter, height = bolt.head
    direction = math.copysign(1, end - y)
    head = Solid(
        prefix + "head",
        "cylinder",
        (diameter / 2, height, 0.0),
        (x, y - direction * height / 2, z),
        "y",
        "steel",
        0,
    )
    shank = Solid(
        prefix + "bolt",
        "cylinder",
        (bolt.diameter / 2, abs(end - y), 0.0),
        (x, (y + end) / 2, z),
        "y",
        "steel",
        0,
    )
    return [with_mass(head, bolt.head_mass), with_mass(shank, mass - bolt.head_mass)]


def _sleeve(
    arm: Arm, name: str, x: float, z: float, length: float, *, bore: float | None = None
) -> Solid:
    outer, stock_bore = arm.drive.rod
    if bore is None:
        bore = stock_bore
    material = arm.drive.material
    return Solid(
        name,
        "tube",
        (outer / 2, bore / 2, length),
        (x, 0.0, z),
        "y",
        material,
        _density(arm, material),
    )


@dataclass(frozen=True)
class Belt:
    small: float
    large: float
    centres: float
    wrap: float

    @property
    def length(self) -> float:
        return (
            self.small * self.wrap
            + self.large * (math.tau - self.wrap)
            + 2 * math.sqrt(self.centres**2 - (self.large - self.small) ** 2)
        )


def roll_belt(arm: Arm) -> Belt:
    """External common tangents, including the unequal pulley wraps."""
    stock = cat.load().roll
    pitch, _, length = stock.belt
    joint = arm.joints[arm.index["forearm_roll"]]
    small = stock.pinion * pitch / math.tau
    large = small * joint.ratio
    if stock.pinion * joint.ratio % 1 or large < small:
        raise SpecError("invalid roll pulley teeth")
    if (max(map(abs, joint.range)) + arm.arm.roll_stop) * joint.ratio >= 180:
        raise SpecError("roll plus spring exceeds single-turn servo travel")
    lo, hi = small + large, length / 2
    if hi <= lo:
        raise SpecError("roll belt too short")
    for _ in range(50):
        centres = (lo + hi) / 2
        belt = Belt(small, large, centres, 2 * math.acos((large - small) / centres))
        if belt.length > length:
            hi = centres
        else:
            lo = centres
    if not math.isclose(belt.length, length):
        raise SpecError("roll belt too short")
    return belt


def _slot(x: float, z: float, w: float, h: float) -> Sheet:
    return Sheet(
        "slot",
        "",
        0,
        0,
        outline=tuple(
            (x + i * w / 2, z + j * h / 2)
            for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))
        ),
    )


def _plate_faces(arm: Arm, L: Layout) -> tuple[float, float]:
    if arm.rear.active or arm.hollow:
        a, b = L.axle_x
        return a - L.t / 2, b - L.t / 2
    depth = cat.load().roll.block[1]
    return L.core_x[0] + depth, L.core_x[1] - depth - L.t


def _square(
    pitch: float, d: float, kind: str = "clearance", note: str = ""
) -> tuple[Hole, ...]:
    return tuple(
        Hole((i * pitch / 2, j * pitch / 2), d, kind, note)
        for i in (-1, 1)
        for j in (-1, 1)
    )


def _roll_mount(arm: Arm, L: Layout, rear: bool) -> Sheet:
    """Both blocks face out. The plate behind the servo supports its straps."""
    g, c = arm.arm, cat.load()
    w = L.fork_inner - g.roll_fit / 2
    tab = w + L.t - g.roll_fit
    a = g.roll_tab / 2
    b = g.roll_tie
    bottom = b
    holes = (
        Hole((0, 0), c.roll.shaft_clearance),
        *_square(c.roll.block[2], c.bolts["m4"].tap_drill, "tap", "M4 x 0.7 block"),
    )
    if arm.rear.active:
        holes = (Hole((0, 0), c.bearings[RING_BEARING].outer, "seat", "6808 envelope"),)
    if arm.hollow:
        race = c.bearings["6708"]
        if race.bore <= 2 * L.outer or race.outer + 0.002 > 2 * min(w, b) + 1e-9:
            raise SpecError("thin roll bearing needs a journal and plate land")
        holes = (
            Hole(
                (0, 0),
                race.outer,
                "clearance",
                "6708 laser opening HOLD fit and retention",
            ),
        )
    # The through-tube drive puts the case between the two bearings.
    supports_servo = not rear if arm.rear.active else rear
    if supports_servo:
        length, width, _ = c.motors["sts3215"].body
        base = roll_belt(arm).centres - c.roll.servo_offset
        bottom = base + length + g.edge
        holes += tuple(
            Hole(
                (side * (width / 2 + g.edge), -base - dz),
                c.bolts["m4"].clearance if arm.hollow else c.bolts["m4"].tap_drill,
                "clearance" if arm.hollow else "tap",
                "M4 servo saddle",
            )
            for side in (-1, 1)
            for dz in (length - 3 * g.edge, length - g.edge)
        )
    return Sheet(
        "roll_back" if rear else "roll_front",
        g.sheet,
        L.t,
        _density(arm, "aluminium"),
        outline=(
            (-w, -bottom),
            (w, -bottom),
            (w, -a),
            (tab, -a),
            (tab, a),
            (w, a),
            (w, b),
            (-w, b),
            (-w, a),
            (-tab, a),
            (-tab, -a),
            (-w, -a),
        ),
        holes=holes,
        note="HOLD through-cuts only, verify bearing fit and retention"
        if arm.hollow
        else "HOLD trial tabs, tap M4, shaft hole clearance only",
    )


def _roll_jackshaft(
    arm: Arm, x: float, z: float, solids: list[Solid], items: list[Item]
) -> None:
    """Belt plane through the tooth face. Both hubs point away from the servo."""
    c = cat.load()
    r, bearing = c.roll, c.bearings["626"]
    bore = r.pinion_bore / 2
    face = x - r.pinion_face / 2
    end = face - r.hub_depth
    if (
        bearing.bore != r.pinion_bore
        or r.jackshaft < r.pinion_face + r.hub_depth + 2 * bearing.width
    ):
        raise SpecError("roll jackshaft does not fit bearings")
    # Reserve the entire flange OD outside the belt, and the pitch circle
    # between the flanges. Hub and coupling lengths await a physical check.
    width = r.belt[1]
    pitch = roll_belt(arm).small
    lip = (r.pinion_face - width) / 2
    solids.append(
        with_mass(
            Solid(
                "roll_pinion",
                "tube",
                (pitch, bore, width),
                (x, 0, z),
                "x",
                "aluminium",
                1,
            ),
            r.pinion_mass,
        )
    )
    for i, sign in enumerate((-1, 1)):
        solids.append(
            Solid(
                f"roll_flange{i}",
                "tube",
                (r.pinion_flange / 2, bore, lip),
                (x + sign * (width + lip) / 2, 0, z),
                "x",
                "aluminium",
                _density(arm, "aluminium"),
            )
        )
    solids.append(
        Solid(
            "roll_pinion_hub",
            "tube",
            (r.pinion_hub / 2, bore, r.hub_depth),
            (end + r.hub_depth / 2, 0, z),
            "x",
            "aluminium",
            _density(arm, "aluminium"),
        )
    )
    start = end - 2 * bearing.width
    solids.append(
        Solid(
            "roll_jackshaft",
            "cylinder",
            (bore, r.jackshaft, 0),
            (start + r.jackshaft / 2, 0, z),
            "x",
            "steel",
            _density(arm, "steel"),
        )
    )
    for i in range(2):
        solids.append(
            with_mass(
                Solid(
                    f"roll_626_{i}",
                    "tube",
                    (bearing.outer / 2, bore, bearing.width),
                    (start + (i + 0.5) * bearing.width, 0, z),
                    "x",
                    "steel",
                    1,
                ),
                bearing.mass,
            )
        )
    items.extend(
        [
            Item(
                f"B&B {r.pinion_part} {r.pinion}T pulley HOLD",
                1,
                f"Ø{2 * bore * 1000:g} mm finished bore",
            ),
            Fastener(
                f"Ground steel jackshaft Ø{2 * bore * 1000:g} × {r.jackshaft * 1000:g} mm HOLD",
                1,
                "cut to coupling fit",
            ),
            Item("bearing 626 HOLD", 2, "outboard carrier and retention pending"),
            Fastener(
                f"C047 matching horn and Ø{2 * bore * 1000:g} mm shaft coupling HOLD",
                1,
                "check horn pattern and axial room",
            ),
        ]
    )


def _roll_fixed(arm: Arm, L: Layout, solids: list[Solid], items: list[Item]) -> None:
    c, g = cat.load(), arm.arm
    stock = c.roll
    height = arm.links["elbow_hub"].end[2]
    width, depth, pitch = stock.block
    for i, x in enumerate(_plate_faces(arm, L)):
        mount = _roll_mount(arm, L, i == 0)
        solids.append(
            _sheet(
                mount.name,
                Placed(mount, "YZ", x, (0, height), mirror_v=g.roll_above),
                mount.density,
            )
        )
        if arm.rear.active or arm.hollow:
            race = c.bearings["6708" if arm.hollow else RING_BEARING]
            ring = Solid(
                f"roll_race{i}",
                "tube",
                (race.outer / 2, race.bore / 2, race.width),
                (L.axle_x[i], 0, height),
                "x",
                "steel",
                1,
            )
            solids.append(with_mass(ring, race.mass))
            continue
        block = Sheet(
            "bearing_unit",
            "",
            depth,
            1,
            outline=_slot(0, 0, width, width).outline,
            holes=(
                Hole((0, 0), stock.bore),
                *_square(pitch, cat.load().bolts["m4"].clearance),
            ),
        )
        unit = _sheet(
            f"roll_block{i}",
            Placed(block, "YZ", L.axle_x[i] - depth / 2, (0, height)),
            1,
        )
        solids.append(with_mass(unit, stock.block_mass))
    belt = roll_belt(arm)
    servo = c.motors["sts3215"]
    length, width, depth = servo.body
    direction = -1 if g.roll_above else 1
    z = height - direction * belt.centres
    back, front = _plate_faces(arm, L)
    x = (front if arm.rear.active else back) - depth / 2
    case = Solid(
        "roll_servo",
        "box",
        (depth, width, length),
        (x, 0, z - direction * (length / 2 - stock.servo_offset)),
        "x",
        "motor",
        1,
    )
    solids.append(with_mass(case, servo.mass))
    # Bridge the body below the horn with two flat straps. Depth and
    # contact pads need checking against a physical case and connectors.
    support = _roll_mount(arm, L, not arm.rear.active)
    for i, hole in enumerate(support.holes[-2:]):
        y, dz = hole.at
        holes = tuple(
            Hole((sign * y, 0), cat.load().bolts["m4"].clearance) for sign in (-1, 1)
        )
        outline, corners = wrap(holes, g.edge)
        strap = Sheet(
            "roll_strap",
            g.sheet,
            L.t,
            support.density,
            outline,
            corners,
            holes=holes,
            note="HOLD servo contact pads and plug clearance",
        )
        solids.append(
            _sheet(
                f"roll_strap{i}",
                Placed(strap, "YZ", x - depth / 2 - L.t, (0, height + direction * dz)),
                strap.density,
            )
        )
    # Nominal pitch cylinders and external tangents. The actual teeth,
    # spring cassette and sensor are still reserved envelopes.
    _, belt_width, _ = stock.belt
    if arm.rear.active:
        x = arm.rear.belt_x
    else:
        face = g.roll_face if arm.hollow else g.socket - stock.register[1] - stock.shaft
        x = face - g.roll_pack - stock.pinion_face / 2
    if arm.rear.active:
        # The alternate hollow roll study has its own belt plane.
        solids.append(
            with_mass(
                Solid(
                    "roll_pinion",
                    "cylinder",
                    (belt.small, belt_width, 0),
                    (x, 0, z),
                    "x",
                    "aluminium",
                    1,
                ),
                stock.pinion_mass,
            )
        )
    else:
        _roll_jackshaft(arm, x, z, solids, items)
    sin = (belt.large - belt.small) / belt.centres
    cos = math.sqrt(1 - sin * sin)

    def tangent(r, dz, offset):
        return ((r + offset) * cos, -dz - (r + offset) * sin)

    web = Sheet(
        "belt_run",
        "",
        belt_width,
        1,
        outline=(
            tangent(belt.large, 0, 0),
            tangent(belt.large, 0, stock.belt_depth),
            tangent(belt.small, belt.centres, stock.belt_depth),
            tangent(belt.small, belt.centres, 0),
        ),
    )
    for sign in (-1, 1):
        placed = Placed(
            web,
            "YZ",
            x - belt_width / 2,
            (0, height),
            mirror=sign < 0,
            mirror_v=g.roll_above,
        )
        run = replace(_sheet(f"roll_belt{sign:+}", placed, 1), material="belt")
        solids.append(with_mass(run, stock.belt_mass / 2))
    if arm.hollow:
        m4 = c.bolts["m4"]
        # Two plates around the case. Verify the remaining pad allowance
        # with two thread pitches still projecting beyond the locknut.
        grip = depth + 2 * L.t + m4.nyloc + 2 * m4.pitch
        strap_length = cat.pick(m4.lengths, grip)
        items.extend(
            [
                Item("bearing 6708 HOLD", 2, "fork plates, check axial retention"),
                bolt_item("m4", strap_length, 4, "roll servo straps HOLD"),
                Fastener("nut m4 nyloc", 4, "roll servo straps HOLD"),
                Fastener(
                    "contact pad HOLD",
                    4,
                    f"roll servo straps, verify {(strap_length - grip) * 1000:g} mm total pad allowance",
                ),
            ]
        )
    else:
        items.extend(
            [
                Item("goBILDA 1622-0032-0012 bearing block", 2, "fork roll plates"),
                Item(
                    "M4 low head screw HOLD",
                    8,
                    "check head against bearing boss and engagement in plates",
                ),
                Item("M4 × 45 screw and contact pad HOLD", 4, "roll servo straps"),
            ]
        )
    count = sum(p.motor == "sts3215" for p in arm.links["forearm"].parts)
    if count:
        items.append(Item("STS3215 C047 12 V", count, "wrist and grip"))
    items.extend(
        [
            Item("STS3215 C047 12 V", 1, "fork roll"),
            Item(
                f"B&B HTD {stock.belt[2] * 1000:g}-{stock.belt[0] * 1000:g}M-{belt_width * 1000:02g} HOLD",
                1,
                "roll drive",
            ),
        ]
    )
    points = core_points(arm, L)
    items.append(bolt_item("m3", L.core_bolt, len(points), "fork core, tap -y ear"))
    face = L.fork_inner + L.t
    for i, (x, z) in enumerate(points):
        prefix = f"core{i}_"
        solids.append(_sleeve(arm, prefix + "support", x, z, g.core_sleeve))
        solids.extend(
            _m3_screw(
                prefix, (x, face, z), -L.fork_inner, c.bolts["m3"].mass(L.core_bolt)
            )
        )


def _rear_rotor(arm: Arm, L: Layout) -> list[Solid]:
    """Through-tube packaging envelopes. Keep the entire cable bore open."""
    r, c = arm.rear, cat.load()
    race, stock = c.bearings[RING_BEARING], c.roll
    alu = _density(arm, "aluminium")
    solids = []

    def ring(
        name: str, x: float, radius: float, width: float, mass: float | None = None
    ):
        shell = Solid(
            name, "tube", (radius, L.outer, width), (x, 0, 0), "x", "aluminium", alu
        )
        solids.append(shell if mass is None else with_mass(shell, mass))

    for i, x in enumerate(L.axle_x):
        ring(f"journal{i}", x, race.bore / 2, race.width)
    width = stock.belt[1]
    ring("driven", r.belt_x, roll_belt(arm).large, width, stock.driven_mass)
    ring(
        "spring_pack",
        r.belt_x - (width + arm.arm.roll_pack) / 2,
        race.outer / 2,
        arm.arm.roll_pack,
        stock.pack_mass,
    )

    # A collar tangent to the cases and three output cassettes. Face
    # locations come from the same radial servo mounts as the short tube.
    length, _, depth = c.motors["sts3215"].body
    for i, part in enumerate(arm.links["forearm"].parts):
        x, y, z = part.at
        radius = math.hypot(y, z)
        if i == 0:
            ring("collar", x, radius - depth, r.collar_width)
        at = (
            x - length / 2 + stock.servo_offset,
            y * (1 + r.drum_width / (2 * radius)),
            z * (1 + r.drum_width / (2 * radius)),
        )
        drum = Solid(
            f"drum{i}",
            "cylinder",
            (r.drum_radius, r.drum_width, 0),
            at,
            part.axis.lstrip("-"),
            "petg",
            1,
        )
        solids.append(with_mass(drum, r.drum_mass))
    return solids


def _hollow_rotor(arm: Arm, L: Layout, solids: list[Solid], items: list[Item]):
    """Wrapped shim stock at the bearings, provisionally printed drive carrier."""
    c = cat.load()
    race, stock = c.bearings["6708"], c.roll
    for i, x in enumerate(L.axle_x):
        solids.append(
            Solid(
                f"journal{i}",
                "tube",
                (race.bore / 2, L.outer, race.width),
                (x, 0, 0),
                "x",
                "steel",
                _density(arm, "steel"),
            )
        )
    face = arm.arm.roll_face
    width = arm.arm.roll_pack
    pitch = roll_belt(arm).large
    if (
        pitch <= race.bore / 2 + stock.belt_depth
        or face <= -arm.bank.setback + width + stock.pinion_face
    ):
        raise SpecError("annular drive has no room for teeth or bank")
    for name, r, inner, d, x, mass in (
        (
            "driven",
            pitch,
            race.bore / 2,
            stock.driven_face,
            face - width - stock.pinion_face / 2,
            stock.driven_mass,
        ),
        (
            "spring_pack",
            race.outer / 2,
            L.outer,
            width,
            face - width / 2,
            stock.pack_mass,
        ),
    ):
        # Fit envelopes with the catalog mass allowance, not fabrication models.
        material = "petg" if name == "driven" else "steel"
        ring = Solid(name, "tube", (r, inner, d), (x, 0, 0), "x", material, 1)
        solids.append(with_mass(ring, mass))
    items.extend(
        [
            Fastener(
                f"wrapped steel shim {(race.bore / 2 - L.outer) * 1000:g} × {race.width * 1000:g} mm HOLD",
                2,
                "tube to 6708, verify shim stock, seam, bonding and retention",
            ),
            Item(
                f"annular {round(math.tau * pitch / stock.belt[0])}T pulley HOLD",
                1,
                "printed fit envelope, verify teeth, material and running support",
            ),
            Item(
                "annular spring cassette and angle sensor HOLD",
                1,
                "stock spring and printed carrier interface unresolved",
            ),
        ]
    )


def _roll_rotor(arm: Arm, L: Layout, solids: list[Solid], items: list[Item]) -> None:
    g, stock = arm.arm, cat.load().roll
    front = g.socket - stock.register[1]
    rear = front - stock.shaft
    steel = _density(arm, "steel")
    alu = _density(arm, "aluminium")
    bore = stock.bore / 2
    solids.append(
        Solid(
            "shaft",
            "cylinder",
            (bore, stock.shaft, 0),
            ((front + rear) / 2, 0, 0),
            "x",
            "steel",
            steel,
        )
    )
    od, length, pitch = stock.hub
    pilot, lip = stock.register
    for side, face, shim in ((-1, rear, g.roll_shims[0]), (1, front, g.roll_shims[1])):
        hub = Solid(
            f"hub{side:+}",
            "tube",
            (od / 2, bore, length),
            (face - side * length / 2, 0, 0),
            "x",
            "aluminium",
            alu,
        )
        boss = Solid(
            f"boss{side:+}",
            "tube",
            (pilot / 2, bore, lip),
            (face + side * lip / 2, 0, 0),
            "x",
            "aluminium",
            alu,
        )
        solids.extend((with_mass(hub, stock.hub_mass - boss.mass), boss))
        solids.append(
            Solid(
                f"shim{side:+}",
                "tube",
                (stock.shim_od / 2, bore, shim),
                (face - side * (length + shim / 2), 0, 0),
                "x",
                "steel",
                steel,
            )
        )
    plug = Sheet(
        "roll_plug",
        g.sheet,
        L.t,
        alu,
        disc=2 * (L.inner - g.plug_gap),
        holes=(
            Hole((0, 0), pilot + g.roll_fit),
            *_square(pitch, cat.load().bolts["m4"].clearance),
        ),
        note="HOLD shim fit and clamp proof load",
    )
    # The cross sleeve goes BETWEEN plug discs, avoiding cross drilling
    # the hub or tapping sheet edges. Reuse the first tube jig station.
    c = cat.load()
    spacer = c.spacers["m4"]
    gap = cat.pick(spacer.lengths, arm.drive.rod[0])
    at = g.socket + L.end_clamp.stations[0] - L.end_clamp.start
    start = front + L.t
    if g.plug_layers < 2 or g.plug_gap <= 0:
        raise SpecError("roll plug requires spaced discs and shim room")
    if (
        min(at - start, start + gap - at, (pitch - spacer.outer) / 2)
        <= arm.drive.rod[0] / 2
    ):
        raise SpecError("roll plug spacers obstruct the cross sleeve")
    for i in range(g.plug_layers):
        solids.append(
            _sheet(
                f"plug{i}", Placed(plug, "YZ", front + i * L.t + (gap if i else 0)), alu
            )
        )
    m4 = c.bolts["m4"]
    grip = g.plug_layers * L.t + gap
    bolt = cat.pick(m4.lengths, grip + m4.diameter)
    if bolt - grip > stock.hub_tap_depth:
        raise SpecError("plug bolts bottom in roll hub")
    for i, hole in enumerate(plug.holes[1:]):
        y, z = hole.at
        solids.append(
            Solid(
                f"post{i}",
                "tube",
                (spacer.outer / 2, spacer.bore / 2, gap),
                (start + gap / 2, y, z),
                "x",
                spacer.material,
                alu,
            )
        )
        shank = Solid(
            f"plug_bolt{i}",
            "cylinder",
            (m4.diameter / 2, grip, 0),
            (front + grip / 2, y, z),
            "x",
            "steel",
            steel,
        )
        solids.append(with_mass(shank, m4.mass(bolt) - m4.head_mass))
        head = Solid(
            f"plug_head{i}",
            "cylinder",
            (m4.head[0] / 2, m4.head[1], 0),
            (front + grip + m4.head[1] / 2, y, z),
            "x",
            "steel",
            steel,
        )
        solids.append(with_mass(head, m4.head_mass))
    items.extend(
        [
            bolt_item("m4", bolt, 4, "plug stack, verify hub engagement"),
            Item(f"spacer m4 x {gap:.3f}", 4, "plug sleeve channel HOLD"),
        ]
    )
    belt = roll_belt(arm)
    centre = rear - g.roll_pack - stock.pinion_face / 2
    driven = Solid(
        "driven",
        "tube",
        (
            belt.large,
            (stock.driven_bore if g.roll_stub else g.roll_relief) / 2,
            stock.driven_face,
        ),
        (centre, 0, 0),
        "x",
        "aluminium",
        1,
    )
    teeth = round(belt.large * math.tau / stock.belt[0])
    if not g.roll_stub:
        items.append(
            Item(
                f"Annular HTD {teeth}T pulley HOLD",
                1,
                f"bank spigot needs Ø{g.roll_relief * 1000:g} mm relief, stock bore incompatible",
            )
        )
    else:
        # The stock pulley runs on its own stub, axially behind the main shaft.
        edge = centre - stock.driven_face / 2
        solids.extend(
            [
                Solid(
                    "driven_hub",
                    "tube",
                    (stock.driven_hub / 2, stock.driven_bore / 2, stock.hub_depth),
                    (edge - stock.hub_depth / 2, 0, 0),
                    "x",
                    "aluminium",
                    alu,
                ),
                Solid(
                    "driven_stub",
                    "cylinder",
                    (stock.driven_bore / 2, rear - edge + stock.hub_depth, 0),
                    ((rear + edge - stock.hub_depth) / 2, 0, 0),
                    "x",
                    "steel",
                    steel,
                ),
            ]
        )
        items.extend(
            [
                Item(
                    f"B&B {stock.driven_part} {teeth}T pulley HOLD",
                    1,
                    f"Ø{stock.driven_bore * 1000:g} mm finished bore, floating stub",
                ),
                Item(
                    f"Ø{stock.driven_bore * 1000:g} mm steel stub and bearing HOLD",
                    1,
                    "verify floating support inside cassette",
                ),
            ]
        )
    pack = Solid(
        "spring_pack",
        "tube",
        (belt.large, g.roll_relief / 2, g.roll_pack),
        (rear - g.roll_pack / 2, 0, 0),
        "x",
        "steel",
        1,
    )
    solids.extend(
        [with_mass(driven, stock.driven_mass), with_mass(pack, stock.pack_mass)]
    )
    items.extend(
        [
            Item("goBILDA 1310-0016-0012 Hyper Hub", 2, "shaft clamps and axial stops"),
            Item(
                f"ground steel shaft {stock.bore * 1000:g} × {stock.shaft * 1000:g} HOLD",
                1,
                "confirm bearing fit and end finish",
            ),
            Item("inner-race shim stack HOLD", 2, "set axial float"),
            Item("metal shim strip assortment HOLD", 1, "plug stack to tube"),
            Item("spring cassette, stops and guide HOLD", 1, "rear hub"),
            Item("opposed compression spring HOLD", 2, "roll torque"),
            Item("MT6701 and magnet HOLD", 1, "read across roll spring"),
        ]
    )


def _clamp_hardware(
    arm: Arm,
    clamp: TubeClamp,
    L: Layout,
    stations: tuple[float, ...],
    *,
    bare: bool = False,
    offsets: tuple[float, ...] = (),
) -> list[Solid]:
    """Socket heads on +y. One cut sleeve per bolt."""
    c = cat.load()
    m3 = c.bolts["m3"]
    solids = []
    for i, x in enumerate(stations):
        prefix = f"hardware{i}_"
        z = offsets[i] if offsets else 0.0
        if not offsets:
            solids.append(
                _sleeve(arm, prefix + "support", x, 0.0, clamp.support.length)
            )
        solids.extend(
            _m3_screw(
                prefix,
                (x, clamp.head_face, z),
                -L.outer if clamp.tapped else clamp.head_face - clamp.bolt,
                m3.mass(clamp.bolt),
            )
        )
        if clamp.tapped:
            continue
        nut = Solid(
            prefix + "nut",
            "tube",
            (m3.nut[0] / math.sqrt(3), m3.diameter / 2, m3.nyloc),
            (x, -L.outer - (0 if bare else L.t) - m3.nyloc / 2, z),
            "y",
            "steel",
            0,
        )
        solids.append(with_mass(nut, _item_mass(c, "nut m3 nyloc")))
    return solids


def build(arm: Arm, link_name: str, hub: Hub, *, mounted: bool = False) -> Build:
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

    cross_holes = ()

    def clamp_tube(
        clamp: TubeClamp,
        positive: Sheet,
        negative: Sheet,
        prefix: str,
    ) -> None:
        nonlocal cross_holes
        for suffix, part, y in (("+", positive, R), ("-", negative, -R - t)):
            solids.append(_sheet(prefix + suffix, _placed(part, x0, inward, y), alu))
        items.extend(clamp.items(where))
        stations = tuple(x0 + inward * u for u in clamp.stations)
        cross_holes = tuple((x, 0.0, c.bolts["m3"].clearance / 2) for x in stations)
        solids.extend(_clamp_hardware(arm, clamp, L, stations))

    if hub.kind == "shoulder":
        lift = strap_sheet(arm, L.shoulder, "lift_strap", lift=True)
        back = strap_sheet(arm, L.shoulder, "shoulder_strap")
        clamp = L.shoulder
        if mounted:
            # Extend the +y strap past the journal.
            eye = Hole((arm.balance.lift_eye, 0), c.bolts["m3"].clearance)
            outline, corners = wrap(clamp.holes() + (eye,), arm.arm.edge)
            lift = replace(
                lift, outline=outline, corners=corners, holes=lift.holes + (eye,)
            )
        clamp_tube(clamp, lift, back, "strap")
        land = R + t
        solids.append(
            _sheet("plate+", _placed(plate_sheet(arm, L), x0, inward, land), alu)
        )
        y_lo = L.shoulder.head_face
        for i, journal in enumerate(L.journals):
            solids.append(
                _sheet(f"journal{i}", _placed(journal, x0, inward, y_lo), alu)
            )
            y_lo += journal.thickness
        screws = _boss_items(L.lift_face - land, where + " plate to the lift motor")
        items.extend(screws)
        for i, h in enumerate(_boss_holes(c)):
            x, z = h.at
            solids.extend(
                _m3_screw(
                    f"boss_hardware{i}_",
                    (x0 + inward * x, land, z),
                    L.lift_face,
                    _item_mass(c, screws[0].part),
                )
            )

    elif hub.kind == "elbow":
        ear = elbow_sheet(arm, L)
        clamp_tube(L.elbow_clamp, ear, ear, "ear")
        # Placeholder only. Show the pilot fit and both retention limits.
        face = L.fork_inner + t
        end = arm.arm.elbow_span / 2
        steel = _density(arm, "steel")
        solids.append(
            Solid(
                "axle",
                "cylinder",
                (ear.holes[0].diameter / 2, 2 * face, 0.0),
                (x0, 0.0, 0.0),
                "y",
                "steel",
                steel,
            )
        )
        for side, sign in ((1, "+"), (-1, "-")):
            solids.append(
                Solid(
                    "retainer" + sign,
                    "cylinder",
                    (arm.arm.retainer_od / 2, end - face, 0.0),
                    (x0, side * (face + end) / 2, 0.0),
                    "y",
                    "steel",
                    steel,
                )
            )

    elif hub.kind == "yoke":
        yoke = yoke_sheet(arm, L)
        if arm.hollow:
            for sign, y in (("+", R), ("-", -R - t)):
                solids.append(_sheet("yoke" + sign, _placed(yoke, x0, inward, y), alu))
            clamp = L.end_clamp
            stations = tuple(x0 + inward * h.at[0] for h in yoke.holes[1:])
            offsets = tuple(h.at[1] for h in yoke.holes[1:])
            solids.extend(_clamp_hardware(arm, clamp, L, stations, offsets=offsets))
            items.extend(clamp.items(where + " external pinch HOLD"))
        else:
            clamp_tube(L.end_clamp, yoke, yoke, "yoke")
        first = len(items)
        items.append(Item("bearing 625", 2, where))
        # Claw-only pivot. Keep these plain BOM items out of the six-line
        # Fastener list, where tripod.assembly replaces this stack.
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
        solids.append(_hardware("hardware", (x0, 0.0, 0.0), items[first:], arm))

    elif hub.kind == "socket" and arm.hollow:
        _hollow_rotor(arm, L, solids, items)
    elif hub.kind == "socket" and arm.rear.active:
        solids.extend(_rear_rotor(arm, L))

    elif hub.kind == "socket":
        _roll_rotor(arm, L, solids, items)
        station = arm.arm.socket + L.end_clamp.stations[0] - L.end_clamp.start
        m3 = c.bolts["m3"]
        bolt = cat.pick(m3.lengths, 2 * R + m3.nyloc + 2 * m3.pitch)
        keeper = TubeClamp(arm.arm.socket, (station,), R, bolt, L.end_clamp.support)
        solids.extend(_clamp_hardware(arm, keeper, L, keeper.stations, bare=True))
        items.extend(keeper.items("tube plug keeper"))
        cross_holes = ((station, 0.0, m3.clearance / 2),)

    elif hub.kind == "fork":
        for side, name in ((1, "fork+"), (-1, "fork-")):
            fork = fork_sheet(arm, L, tapped=side < 0)
            y_lo = L.fork_inner if side > 0 else -L.fork_inner - t
            solids.append(_sheet(name, _placed(fork, x0, 1.0, y_lo), alu))
            bearing = c.bearings["688"]
            seat = Solid(
                name + "_bearing",
                "tube",
                (fork.holes[0].diameter / 2, bearing.bore / 2, bearing.width),
                (x0, y_lo + t / 2, 0.0),
                "y",
                "steel",
                0.0,
            )
            solids.append(with_mass(seat, bearing.mass))
        items.append(Item("bearing 688", 2, where + ": elbow pin"))
        _roll_fixed(arm, L, solids, items)
        pins = _rod_pins(arm, L, fork=True)
        solids.extend(pins.solids)
        items.extend(pins.items)
    else:
        raise ValueError(hub.kind)
    return Build(solids, items, cross_holes)


def _cut_stock(
    kind: str, lengths: tuple[float, ...], length: float, qty: int, where: str
) -> Item:
    """Buy the next stock size. Geometry and mass use the finished length."""
    stock = cat.pick(lengths, length)
    if stock > length + 1e-9:
        where += f", trim to {length * 1000:g} mm"
    return Fastener(f"{kind} m6 x {stock:.3f}", qty, where)


def _fork_tie(arm: Arm, i: int, grip: float) -> Build:
    """One head at +y, a continuous M6 through both balls and a nut at -y."""
    c = cat.load()
    bolt = c.bolts["m6"]
    bore = c.spacers["m6"].bore
    od, stock_bore = arm.drive.rod
    if not stock_bore < bolt.diameter < bore < od or bolt.clearance >= od:
        raise SpecError(
            "fork tie needs drillable stock with a bearing land on each ear"
        )
    if bolt.diameter != c.rod_ends["pos6"].bore:
        raise SpecError("fork bolt must fit the rod-end balls")
    length = arm.drive.fork_bolts[i]
    if length < grip + bolt.nyloc + 2 * bolt.pitch:
        raise SpecError("fork bolt must reach two pitches beyond the locknut")
    x, z = arm.drive.pins[i]
    prefix = f"pin{i}_"
    seat = grip / 2
    head = Solid(
        prefix + "head",
        "cylinder",
        (bolt.head[0] / 2, bolt.head[1], 0.0),
        (x, seat + bolt.head[1] / 2, z),
        "y",
        "steel",
        0,
    )
    shank = Solid(
        prefix + "bolt",
        "cylinder",
        (bolt.diameter / 2, length, 0.0),
        (x, seat - length / 2, z),
        "y",
        "steel",
        0,
    )
    nut = Solid(
        prefix + "nut",
        "tube",
        (bolt.nut[0] / math.sqrt(3), bolt.diameter / 2, bolt.nyloc),
        (x, -seat - bolt.nyloc / 2, z),
        "y",
        "steel",
        0,
    )
    solids = [
        _sleeve(arm, prefix + "cross", x, z, arm.arm.core_sleeve, bore=bore),
        with_mass(head, bolt.head_mass),
        with_mass(shank, bolt.mass_per_metre * length),
        with_mass(nut, _item_mass(c, "nut m6 nyloc")),
    ]
    location = f"fork {'AB'[i]}"
    smooth = grip - arm.drive.fork_stacks[i][1]
    note = (
        f"{location} HOLD, smooth through {smooth * 1000:g} mm, "
        f"full thread by {grip * 1000:g} mm from under head"
    )
    return Build(
        solids,
        [bolt_item("m6", length, 1, note), Fastener("nut m6 nyloc", 1, location)],
    )


def spacer_length(stack: float) -> float:
    """Whole millimetres are tube. A shim takes the remainder."""
    return math.floor(stack * 1000) / 1000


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
        pin = ball + sum(stack)
        location = f"{where} {'AB'[i]}"
        face = L.fork_inner + L.t if fork else L.ring_y + i * L.t
        if fork:
            tie = _fork_tie(arm, i, 2 * (face + pin))
            solids.extend(tie.solids)
            items.extend(tie.items)
        else:
            pin = cat.nearest(bolt.lengths, pin, 1e-8)
            items.append(
                Fastener(f"shoulder s6 x {pin:.3f}", 2, location + ", M5 tip flush")
            )
        # Start at either end of the stack and finish against the ball.
        # The larger shim OD matters where the pin sweeps around the turret.
        rings = []
        outer = " outer" if fork else " head"
        spacer, shim = c.spacers["m6"], c.shims["s6"]
        for j, length in enumerate(stack):
            whole = spacer_length(length)
            if whole:
                rings.append(
                    (
                        f"sleeve{j}",
                        pin - whole if j else 0.0,
                        (spacer.outer / 2, spacer.bore / 2, whole),
                        spacer.material,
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
                    Fastener("shim s6", 2, location + (outer if j else " plate"))
                )
        for side in (-1, 1):
            sign = side if fork or i == 1 else -side
            y = side * face
            prefix = f"pin{i}_{side}"
            if not fork:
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
    items = _boss_items(
        L.crank_y - L.elbow_face - arm.arm.sink, "crank to the elbow motor"
    )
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
            _cut_stock(
                "standoff",
                c.standoffs["m6"].lengths,
                L.bridge,
                len(posts),
                "crank bridge",
            ),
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
        bolt_item("m3", balance_mount(arm).bolt, 6, "turret base to the pan motor"),
    ]
    solids.append(_hardware("hardware", (axis_at[0], 0.0, L.base_z), items, arm))
    return Build(solids, items)


@dataclass(frozen=True)
class BalanceMount:
    plate: Sheet
    bolt: float
    engagement: float
    spring_bottom: float  # from lift axis
    screw_bottom: float  # from lift axis
    travel: tuple[float, float]  # nut centre heights


def balance_mount(arm: Arm) -> BalanceMount:
    """Provisional sandwich plate. The existing U keeps its developed length."""
    c, L, b = cat.load(), layout(arm), arm.balance
    drive = c.adjuster
    base = base_sheet(arm, L)
    boss = c.motors["gim8108"].output_holes
    assert boss
    m3 = c.bolts[boss.thread]
    stack = L.t + L.tb + b.washer
    screw = cat.pick(m3.lengths, stack + 0.6 * boss.depth)
    if screw >= stack + boss.depth:
        raise SpecError("balance plate screws bottom out in pan boss")
    # Keep a narrow spine under the U. Widen for the two motor feet and rails.
    x, y, h = drive.motor
    w = arm.arm.turret_width / 2
    nose = -b.rear + x / 2 + arm.arm.edge
    back = -b.spring_back - b.support_gap - arm.arm.edge
    lanes = (b.lift.lane, b.crank.lane)
    side = max(map(abs, lanes)) + y / 2 + arm.arm.edge
    front = arm.stops.pan[1] + arm.arm.edge
    outline = (
        (back, -side),
        (nose, -side),
        (nose + w, -w),
        (w, -w),
        (w, -side),
        (front, -side),
        (front, side),
        (w, side),
        (w, w),
        (nose + w, w),
        (nose, side),
        (back, side),
    )
    pitch = drive.mount_pitch / 2
    feet = tuple(
        Hole((-b.rear + dx, lane + dy), m3.clearance, note="stepper foot")
        for lane in lanes
        for dx in (-pitch, pitch)
        for dy in (-pitch, pitch)
    )
    plate = Sheet(
        "balance_plate",
        arm.arm.sheet,
        L.t,
        arm.materials[c.sheets[arm.arm.sheet].material].density,
        outline,
        holes=base.holes
        + deck_holes(arm)
        + feet
        + tuple(
            Hole((-b.spring_back, lane), m3.clearance, note="fixed spring eye")
            for lane in lanes
        ),
    )
    bottom = L.base_z + h - arm.arm.shoulder_height
    reserve = drive.nut_length / 2 + drive.end_allowance
    if not 2 * reserve < b.screw_length <= drive.length:
        raise SpecError("balance screw outside usable stock")
    travel = bottom + reserve, bottom + b.screw_length - reserve
    return BalanceMount(
        plate, screw, screw - stack, bottom - h + b.eye_height, bottom, travel
    )


def balance_solids(arm: Arm, mount: BalanceMount) -> list[Solid]:
    """Fixed hardware in turret coordinates. Movable carriage inertia is
    approximated at the datum height. Its actual shape is drawn at runtime."""
    L, b = layout(arm), arm.balance
    d = replace(cat.load().adjuster, length=b.screw_length)
    z = L.base_z
    plate = mount.plate
    out = [_sheet(plate.name, Placed(plate, "XY", z - plate.thickness), plate.density)]
    for name, spring in (("lift", b.lift), ("crank", b.crank)):
        y = spring.lane
        x = -b.rear
        h = d.motor[2]
        centre = z + h + d.length / 2
        guide = d.guide_width
        out.extend(
            [
                with_mass(
                    Solid(
                        name + "_stepper",
                        "box",
                        d.motor,
                        (x, y, z + h / 2),
                        "z",
                        "motor",
                        1,
                    ),
                    d.motor_mass,
                ),
                Solid(
                    name + "_tr8",
                    "cylinder",
                    (d.diameter / 2, d.length, 0),
                    (x, y, centre),
                    "z",
                    "steel",
                    _density(arm, "steel"),
                ),
                with_mass(
                    Solid(
                        name + "_guide",
                        "box",
                        (guide, guide, d.length + h),
                        (x - b.guide_offset, y, centre - h / 2),
                        "z",
                        "aluminium",
                        1,
                    ),
                    d.guide_mass,
                ),
                # Lump the spring at its fixed foot for the pan inertia.
                with_mass(
                    Solid(
                        name + "_eye",
                        "cylinder",
                        (cat.load().bolts["m3"].diameter / 2, b.eye_height, 0),
                        (-b.spring_back, y, z + b.eye_height / 2),
                        "z",
                        "steel",
                        1,
                    ),
                    spring.stock.mass,
                ),
                # At the guide, inside the rail. Only the mass matters here.
                lump(
                    name + "_slider",
                    b.carriage_mass,
                    (x - b.guide_offset, y, arm.arm.shoulder_height + arm.arm.post),
                    "aluminium",
                    guide,
                ),
            ]
        )
    # Common transverse support through the two cheeks, with independent
    # sheaves on either side. Guide brackets land on the other two ties.
    bolt = cat.load().bolts["m4"]
    for name, x, height in (
        ("return", -b.spring_back + b.pulley, b.return_height),
        ("rail_lower", -b.rear - b.guide_offset, b.rail_ties[0]),
        ("rail_upper", -b.rear - b.guide_offset, b.rail_ties[1]),
    ):
        span = (
            b.lift.lane
            - b.crank.lane
            + (b.beam_width if name == "return" else -d.guide_width)
        )
        out.append(
            Solid(
                name + "_axle",
                "cylinder",
                (bolt.diameter / 2, span, 0),
                (x, (b.lift.lane + b.crank.lane) / 2, arm.arm.shoulder_height + height),
                "y",
                "steel",
                _density(arm, "steel"),
            )
        )
    for name, s in (("lift", b.lift), ("crank", b.crank)):
        out.append(
            Solid(
                name + "_return",
                "tube",
                (b.pulley, bolt.diameter / 2, b.beam_width),
                (
                    -b.spring_back + b.pulley,
                    s.lane,
                    arm.arm.shoulder_height + b.return_height,
                ),
                "y",
                "aluminium",
                _density(arm, "aluminium"),
            )
        )
    out.extend(frame(arm, L))
    out.extend(angle_feet(arm, L))
    return out


def pan_holes(arm: Arm) -> tuple[Hole, ...]:
    lo, hi = arm.stops.pan
    return tuple(
        Hole(
            radial(r, arm.stops.pan_phase),
            cat.load().bolts["m4"].clearance,
            note="pan dog",
        )
        for r in (lo + arm.arm.edge, hi - arm.arm.edge)
    )


def brace_holes(arm: Arm) -> tuple[Hole, ...]:
    y = arm.stops.foot_y + cat.load().sheets[arm.arm.web_sheet].thickness
    return tuple(
        Hole(
            (arm.stops.brace_x, v),
            cat.load().bolts["m4"].clearance,
            note="web to U angle",
        )
        for v in (-y, y)
    )


def deck_holes(arm: Arm) -> tuple[Hole, ...]:
    b, s = arm.balance, arm.stops
    L = layout(arm)
    web = s.foot_y + cat.load().sheets[arm.arm.web_sheet].thickness
    lift = s.foot_y + L.t
    return pan_holes(arm) + tuple(
        Hole((x, y), cat.load().bolts["m4"].clearance, note="angle foot")
        for x, y in (
            (-b.spring_back, web),
            (-b.spring_back, -web),
            (s.chock_x, lift),
            (s.chock_x, -lift),
            (s.chock_x, L.crank_y + s.foot_y),
        )
    )


def _flat(
    arm: Arm,
    name: str,
    points: tuple[Point, ...],
    holes: tuple[Hole, ...] = (),
    note: str = "",
) -> Sheet:
    g = arm.arm
    return Sheet(
        name,
        g.sheet,
        cat.load().sheets[g.sheet].thickness,
        _density(arm, "aluminium"),
        points,
        holes=holes,
        note=note,
    )


def _xz(part: Sheet, y: float, origin: Point = (0, 0), suffix: str = "") -> Solid:
    return _sheet(part.name + suffix, Placed(part, "XZ", y, origin), part.density)


def _pocket(
    arm: Arm,
    outline: tuple[Point, ...],
    angle: float,
    radii: tuple[float, float],
    direction: int,
    tangent: float = 0,
    thickness: float | None = None,
) -> tuple[Point, ...]:
    """Laser cut the recess into the edge. Leave half the face as a positive stop."""
    a, b = radii
    middle = (a + b) / 2
    depth = (arm.stops.pad if thickness is None else thickness) * (
        1 - arm.stops.compression
    )

    def at(r: float, v: float = 0) -> Point:
        return radial(r, angle, tangent - direction * v)

    points = []
    for i, p in enumerate(outline):
        if math.dist(p, at(a)) > 1e-8:
            points.append(p)
        q = outline[(i + 1) % len(outline)]
        if math.dist(p, at(a)) < 1e-8 and math.dist(q, at(b)) < 1e-8:
            points.extend((at(a, depth), at(middle, depth), at(middle)))
        if math.dist(p, at(b)) < 1e-8 and math.dist(q, at(a)) < 1e-8:
            points.extend((at(middle), at(middle, depth), at(a, depth)))
    if len(points) != len(outline) + 2:
        raise SpecError("stop pocket needs a radial face")
    return tuple(points)


def _pad(
    arm: Arm,
    name: str,
    angle: float,
    radii: tuple[float, float],
    direction: int,
    offset: float,
    depth: float,
    origin: Point = (0, 0),
    plane: str = "XZ",
    tangent: float = 0,
    thickness: float | None = None,
) -> Solid:
    """Bond strip to the inboard half of a stop. Outboard half is metal."""
    a, b = radii
    b = (a + b) / 2
    mat = arm.materials["urethane"]
    if thickness is None:
        thickness = arm.stops.pad
    tangent -= direction * thickness * (1 - arm.stops.compression)
    points = tuple(
        radial(r, angle, tangent + v)
        for r, v in (
            (a, 0),
            (b, 0),
            (b, direction * thickness),
            (a, direction * thickness),
        )
    )
    pad = Sheet(name, "", depth, mat.density, points)
    return replace(
        _sheet(name, Placed(pad, plane, offset, origin), mat.density),
        material="urethane",
    )


def frame(arm: Arm, L: Layout) -> list[Solid]:
    """Twin centre webs. Both the diagonal and the upper stop react into
    the U via the toe. The two steppers straddle the webs."""
    b, s, g = arm.balance, arm.stops, arm.arm
    c = cat.load()
    floor = L.base_z - g.shoulder_height
    high = b.return_height
    rear = -b.spring_back
    axle = rear + b.pulley
    guide = -b.rear - b.guide_offset
    edge = g.edge
    low, up = arm.joints[arm.index["shoulder_lift"]].range
    a, d = s.lift
    rim = s.collar_radius
    root = (0, g.shoulder_height)
    holes = tuple(
        Hole(p, c.bolts["m4"].clearance, note="web tie")
        for p in (
            (rear, floor + s.foot_height),
            (s.brace_x, floor + L.tb + s.foot_height),
            (guide, b.rail_ties[0]),
            (guide, b.rail_ties[1]),
            (axle, high),
        )
    )
    back = rear - b.support_gap
    toe = -g.turret_width / 2
    front = s.web_front
    top = high + b.pulley
    points = (
        (back, floor),
        (toe, floor),
        (toe, floor + L.tb),
        (s.brace_x + edge, floor + L.tb),
        (s.brace_x + edge, floor + L.tb + s.foot_height + edge),
        (front, floor + L.tb + s.foot_height + edge),
        (front, s.web_knee),
        radial(a, up, rim),
        radial(d, up, rim),
        (guide + 2 * edge, top),
        (back, top),
    )
    points = _pocket(arm, points, up, s.lift, -1, rim)
    web = _flat(
        arm,
        "balance_web",
        points,
        holes,
        "pair back to back between motors, bolt through angles",
    )
    windows = tuple(_flat(arm, "relief", profile) for profile in s.windows)
    web = replace(
        web,
        windows=windows,
        stock=g.web_sheet,
        thickness=c.sheets[g.web_sheet].thickness,
    )
    out = []
    for sign, y in (("+", 0), ("-", -web.thickness)):
        out.append(_xz(web, y, root, sign))
    out.append(
        _pad(
            arm,
            "lift_upper_pad",
            up,
            s.lift,
            -1,
            -web.thickness,
            2 * web.thickness,
            root,
            tangent=rim,
        )
    )
    # The lower stop is separate so the upper arm can pass between them.
    inner, outer = radial(a, low, -rim), radial(d, low, -rim)
    chock = _flat(
        arm,
        "lift_chock",
        (
            (inner[0] - edge, floor),
            (outer[0], floor),
            outer,
            inner,
            (inner[0] - edge, inner[1]),
        ),
        (
            Hole(
                (s.chock_x, floor + s.foot_height),
                c.bolts["m4"].clearance,
                note="chock tie",
            ),
        ),
    )
    chock = replace(chock, outline=_pocket(arm, chock.outline, low, s.lift, 1, -rim))
    for sign, y in (("+", 0), ("-", -L.t)):
        out.append(_xz(chock, y, root, sign))
    out.append(
        _pad(arm, "lift_lower_pad", low, s.lift, 1, -L.t, 2 * L.t, root, tangent=-rim)
    )
    angle = arm.drive.crank_min + s.crank_phase
    inner, outer = (radial(r, angle) for r in s.crank)
    chock = _flat(
        arm,
        "crank_chock",
        (
            (inner[0] - edge, floor),
            (outer[0] + edge, floor),
            (outer[0] + edge, outer[1]),
            outer,
            inner,
            (inner[0] - edge, inner[1] - 2 * edge),
        ),
        tuple(
            Hole(
                (x, floor + s.foot_height), c.bolts["m3"].clearance, note="crank chock"
            )
            for x in s.crank_holes
        ),
    )
    chock = replace(chock, outline=_pocket(arm, chock.outline, angle, s.crank, 1))
    out.append(_xz(chock, L.crank_y - L.t, root))
    out.append(_pad(arm, "crank_pad", angle, s.crank, 1, L.crank_y - L.t, L.t, root))
    return out


def pan_stop(arm: Arm, ground: bool) -> list[Solid]:
    """Laminated pan sector on the stationary base, striker under the deck."""
    L = layout(arm)
    s = arm.stops
    a, b = s.pan
    alpha = s.pan_half
    if ground:
        lo, hi = arm.joints[arm.index["shoulder_pan"]].range
        start, end = s.pan_phase + hi + alpha, s.pan_phase + 360 + lo - alpha
        holes = tuple(
            Hole(radial(r, angle), cat.load().bolts["m4"].clearance, note="ground stop")
            for angle in (start + alpha, end - alpha)
            for r in (a + arm.arm.edge, b - arm.arm.edge)
        )
        name = "pan_block"
        layers = 4
        z = 0
    else:
        start, end = s.pan_phase - alpha, s.pan_phase + alpha
        holes = pan_holes(arm)
        name = "pan_dog"
        layers = 3
        z = L.base_z - (layers + 1) * L.t
    if end - start <= 0 or (ground and end - start <= 2 * alpha):
        raise SpecError("insufficient pan dead sector")
    # Break the chord at the middle to clear the motor.
    mid = (start + end) / 2
    profile = tuple(
        radial(r, v)
        for r, v in ((a, start), (b, start), (b, mid), (b, end), (a, end), (a, mid))
    )
    if ground:
        for angle, sign in ((start, -1), (end, 1)):
            profile = _pocket(arm, profile, angle, s.pan, sign)
    plate = _flat(arm, name, profile, holes)
    out = [
        _sheet(name + str(i), Placed(plate, "XY", z + i * L.t), plate.density)
        for i in range(layers)
    ]
    if ground:
        for angle, sign in ((start, -1), (end, 1)):
            out.append(
                _pad(
                    arm,
                    f"pan_pad{sign}",
                    angle,
                    s.pan,
                    sign,
                    z,
                    layers * L.t,
                    plane="XY",
                )
            )
    return out


def arm_stops(arm: Arm) -> tuple[list[Solid], list[Solid]]:
    L, s = layout(arm), arm.stops
    a, b = s.lift
    collar = Solid(
        "lift_split_collar",
        "tube",
        (s.collar_radius, L.outer, b - a),
        ((a + b) / 2, 0, 0),
        "x",
        "aluminium",
        _density(arm, "aluminium"),
    )
    upper = [collar]
    fork = []
    if not arm.arm.elbow_stops:
        return upper, fork
    a, b = s.elbow
    half = s.elbow_half
    dog = _flat(
        arm,
        "elbow_dog",
        tuple(
            radial(r, v)
            for r, v in ((a, 90 - half), (b, 90 - half), (b, 90 + half), (a, 90 + half))
        ),
        dog_holes(arm),
    )
    for sign, y in ((1, L.fork_inner - L.t), (-1, -L.fork_inner)):
        fork.append(_xz(dog, y, suffix=str(sign)))
        for angle, direction in zip(elbow_faces(arm), (-1, 1), strict=True):
            upper.append(
                _pad(
                    arm,
                    f"elbow_pad{sign}_{direction}",
                    angle,
                    s.elbow,
                    direction,
                    L.outer if sign > 0 else -L.outer - L.t,
                    L.t,
                    (arm.links["upper_arm"].length, 0),
                    thickness=s.elbow_pad,
                )
            )
    for i, hole in enumerate(dog.holes):
        fork.append(
            Solid(
                f"dog_tie{i}",
                "cylinder",
                (cat.load().bolts["m3"].diameter / 2, 2 * (L.fork_inner + L.t), 0),
                (0, 0, hole.at[1]),
                "y",
                "steel",
                _density(arm, "steel"),
            )
        )
    return upper, fork


def stationary(arm: Arm) -> list[Solid]:
    blocks = pan_stop(arm, True)
    plate = blocks[0].sheet
    assert plate
    h = arm.stops.base_half
    base = _flat(
        arm,
        "ground",
        (),
        plate.sheet.holes,
        "HOLD verify pan rear pattern and bench anchors",
    )
    base = replace(base, disc=2 * h)
    return [_sheet("plate", Placed(base, "XY", -base.thickness), base.density), *blocks]


def balance_items(arm: Arm) -> list[Item]:
    b, s = arm.balance, arm.stops
    d = cat.load().adjuster
    out = [
        Item(
            f"TR8×8 × {b.screw_length * 1000:g} mm with stepper, thrust bearing, nut and positive lock",
            2,
            "slides",
        ),
        Item(
            f"{d.guide_width * 1000:g} mm guide × {(b.screw_length + d.motor[2]) * 1000:g} mm with carriage",
            2,
            "slides",
        ),
        Item(f"Ø{b.pulley * 2000:g} pitch pulley", 4, "return and slides"),
        Fastener("M4 moving sheave axle TBD", 2, "slides", pending=True),
        Fastener("M3 socket head TBD", 8, "deck stepper feet", pending=True),
        Fastener(
            "M3 low head TBD", 8, "moving cheeks, verify rear clearance", pending=True
        ),
        Fastener("M3 clevis with cable end", 4, "spring anchors"),
        Fastener(
            "Adjustable line termination HOLD",
            2,
            "allow measured spring trim and extra line for terminations",
        ),
        Fastener(
            "M4 axle, nuts and spacing sleeves TBD",
            3,
            "web guide ties and shared return",
            pending=True,
        ),
        Fastener(
            f"Split aluminium collar ID {arm.tube.outer * 1000:g} OD {s.collar_radius * 2000:g} width {(s.lift[1] - s.lift[0]) * 1000:g} mm",
            1,
            "lift stop",
        ),
        Item(
            f"{s.pad * 1000:g} mm microcellular urethane strips with adhesive",
            5,
            "pan, lift and crank",
        ),
        Fastener(
            "M3 washer", round(6 * b.washer / cat.load().bolts["m3"].washer[1]), "deck"
        ),
    ]
    for key, style, qty, where in (
        ("m4", "low head", 7, "angle bases, verify underside sweep"),
        ("m4", "socket head", 3, "web ties and lift chock"),
        ("m3", "socket head", 2, "crank chock"),
        ("m4", "flush head", 6, "pan dog and ground block"),
    ):
        out.append(Fastener(f"{key.upper()} {style} TBD", qty, where, pending=True))
        out.append(Fastener(f"nut {key} nyloc", qty, where + " HOLD"))
    if arm.arm.elbow_stops:
        out.extend(
            [
                Fastener(
                    "M3 low profile through tie with spacers TBD",
                    2,
                    "fork stops",
                    pending=True,
                ),
                Item(
                    f"{s.elbow_pad * 1000:g} mm microcellular urethane strips with adhesive",
                    4,
                    "paired fork",
                ),
            ]
        )
    for name, p in (("lift", b.lift), ("crank", b.crank)):
        out.extend(
            [
                Item(
                    f"Lee Spring {p.part} extension HOLD {p.rate / 1000:g} N/mm, initial {p.initial:g} N, free {p.free * 1000:g} mm, OD {p.outer * 1000:g} mm, max {p.stock.max_length * 1000:g} mm / {p.stock.max_load:g} N",
                    1,
                    name,
                ),
                Item(
                    f"Ø{b.cable_radius * 2000:g} mm line, nominal working length {p.cable * 1000:g} mm",
                    1,
                    name,
                ),
            ]
        )
    return out


def carriage(arm: Arm, lane: float, height: float) -> Placed:
    """Inboard cheek, leaving the transfer strand in its own plane."""
    c, b = cat.load(), arm.balance
    guide = -b.rear - b.guide_offset
    stock = arm.stops.angle_sheet
    thickness = c.sheets[stock].thickness
    pitch = c.adjuster.mount_spacing
    holes = tuple(
        Hole((x + dx, 0), c.bolts["m3"].clearance, note="carrier")
        for x in (guide, -b.rear)
        for dx in (-pitch / 2, pitch / 2)
    )
    holes += (Hole((-b.pulley, 0), c.bolts["m4"].clearance, note="moving sheave"),)
    x0 = guide - pitch / 2 - arm.arm.edge
    x1 = -b.pulley + arm.arm.edge
    half = b.beam_depth / 2
    plate = Sheet(
        "slide_cheek",
        stock,
        thickness,
        _density(arm, "aluminium"),
        ((x0, -half), (x1, -half), (x1, half), (x0, half)),
        holes=holes,
        note="HOLD confirm stock carriage and nut patterns",
    )
    y = lane - math.copysign(c.adjuster.guide_width / 2, lane)
    return Placed(plate, "XZ", y - thickness if y > 0 else y, (0, height))


def datum_hardware(arm: Arm) -> list[Solid]:
    """Static CAD envelopes for the moving parts that Rerun draws live.
    Use the same zero-angle pose as the CAD hinge frames."""
    from robot.arm.balance import slides

    b = arm.balance
    out = []
    for name, slide in zip(("lift", "crank"), slides(arm), strict=True):
        h = arm.arm.shoulder_height + slide.height
        s = slide.spring
        y = s.lane
        cheek = carriage(arm, y, h)
        beam = _sheet(name + "_slider", cheek, cheek.sheet.density)
        axle = Solid(
            name + "_sheave_axle",
            "cylinder",
            (
                cat.load().bolts["m4"].diameter / 2,
                slide.drive.guide_width + cheek.sheet.thickness,
                0,
            ),
            (-b.pulley, y - math.copysign(cheek.sheet.thickness / 2, y), h),
            "y",
            "steel",
            _density(arm, "steel"),
        )
        pulley = Solid(
            name + "_pulley",
            "tube",
            (b.pulley, axle.size[0], b.beam_width),
            (-b.pulley, y, h),
            "y",
            "aluminium",
            _density(arm, "aluminium"),
        )
        nut = Solid(
            name + "_nut",
            "tube",
            (
                slide.drive.guide_width / 2,
                slide.drive.diameter / 2,
                slide.drive.nut_length,
            ),
            (-b.rear, y, h),
            "z",
            "steel",
            1,
        )
        out.extend(
            [
                beam,
                pulley,
                axle,
                with_mass(nut, b.carriage_mass - pulley.mass - axle.mass - beam.mass),
            ]
        )
        length = slide.pull(0).length
        spring = Solid(
            name + "_spring",
            "cylinder",
            (s.outer / 2, length, 0),
            (-b.spring_back, y, arm.arm.shoulder_height + slide.bottom + length / 2),
            "z",
            "steel",
            1,
        )
        out.append(with_mass(spring, s.stock.mass))
    return out


def _angle_panel(arm: Arm, crank: bool, face: str) -> Sheet:
    """Single 90° bend, outside dimensions. Place the holes from the
    outer corner in the assembly and from the free edges in the flat."""
    c, s = cat.load(), arm.stops
    stock = c.sheets[s.angle_sheet]
    t = stock.thickness
    half = s.angle_width / 2
    if crank:
        half += (s.crank_holes[1] - s.crank_holes[0]) / 2
    name = "crank_angle" if crank else "web_angle"
    span = s.angle_length
    upright = s.angle_height
    xs = tuple(x - s.chock_x for x in s.crank_holes) if crank else (0.0,)
    hole = c.bolts["m3" if crank else "m4"].clearance
    bends = ()
    holes = ()
    if face == "flat":
        # Inside radius = stock thickness. Allow for both tangent setbacks.
        band = math.pi / 2 * t * (1 + stock.k_factor)
        bend = span - 2 * t + band / 2
        bends = (((-half, bend), (half, bend)),)
        length = span + upright - 4 * t + band
        tie = length - s.foot_height
    elif face == "sole":
        length = span
    else:
        length = upright - t
        tie = s.foot_height - t
    if face != "sole":
        holes = tuple(Hole((x, tie), hole, note="angle tie") for x in xs)
    if face != "rise":
        holes += (Hole((0, s.foot_y), c.bolts["m4"].clearance, note="angle foot"),)
    flat = face == "flat"
    return Sheet(
        name if flat else name + "_" + face,
        s.angle_sheet,
        t,
        _density(arm, stock.material),
        ((-half, 0), (half, 0), (half, length), (-half, length)),
        holes=holes,
        bends=bends,
        qty=1 if crank else 6,
        part_of="" if flat else name,
        note=f"bend 90°, inside R{t * 1000:g} mm, K {stock.k_factor:g}",
    )


def angle_flat(arm: Arm, crank: bool) -> Sheet:
    return _angle_panel(arm, crank, "flat")


def angle_feet(arm: Arm, L: Layout) -> list[Solid]:
    out = []
    for i, h in enumerate(brace_holes(arm) + deck_holes(arm)[len(pan_holes(arm)) :]):
        x, y = h.at
        crank = math.isclose(y, L.crank_y + arm.stops.foot_y)
        sign = 1 if y > 0 or crank else -1
        base = L.base_z + (L.tb if x == arm.stops.brace_x else 0)
        edge = y - sign * arm.stops.foot_y
        sole = _angle_panel(arm, crank, "sole")
        rise = _angle_panel(arm, crank, "rise")
        t = sole.thickness
        out.append(
            _sheet(
                f"foot{i}",
                Placed(sole, "XY", base, (x, edge), mirror_v=sign < 0),
                sole.density,
            )
        )
        out.append(_xz(rise, edge + min(0, sign * t), (x, base + t), str(i)))
    return out
