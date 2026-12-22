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
from robot.arm import roll
from robot.arm.sheet import Hole, Placed, Point, Sheet, circle_holes, wrap
from robot.arm.solid import Fastener, Item, Solid, add, lump, with_mass
from robot.arm.spec import Arm, Hub, Part, SpecError, Vec

DISC = 0.048  # a hub disc on a GIM boss: inside the Ø52 boss hole, over the Ø25 bolts
BOSS_HOLE = 0.052
# The +y crank ring turns on the lift hub's journal in the arm's one thin section,
# the same bearing as the roll plates.
RING_BEARING = cat.load().roll.journal_bearing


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


def elbow_plane(arm: Arm) -> float:
    """Centre the two sectors on the laminate clamped directly to the fork."""
    c = arm.capstan
    if not arm.split.enabled:
        return c.plane
    stock = cat.load().sheets
    fork = arm.arm.core_sleeve / 2 + stock[arm.arm.sheet].thickness
    return fork + c.track + (arm.split.journal_layers + 0.5) * stock[c.rim].thickness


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
        if lift and arm.split.enabled:
            # A second flat profile provides head relief on the -Y side.
            half = c.sheets[arm.capstan.adapter].thickness
            if not math.isclose(2 * half, t) or half <= m3.head[1]:
                raise SpecError("shoulder relief layer must clear M3 heads")
            bolt = cat.pick(m3.lengths, grip + half + m3.nyloc + m3.pitch)
            return TubeClamp(start, stations, head_face, bolt, full)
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
    elbow_stack(arm)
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

    if not arm.linkage_reference:
        module = arm.capstan
        lift_face = (
            module.plane
            + module.width / 2
            + module.journal_length
            + c.sheets[module.adapter].thickness
        )
        elbow_face = -lift_face + (module.plane - elbow_plane(arm))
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
    """Radius and tangential offset in the working plane."""
    a = math.radians(degrees)
    return r * math.cos(a) - offset * math.sin(a), r * math.sin(a) + offset * math.cos(
        a
    )


@dataclass(frozen=True)
class ElbowStack:
    bearing_face: float
    groove_start: float
    land: float
    insertion: float
    play: float
    thin_play: float
    tool_gap: float
    shim_margin: float


def elbow_stack(arm: Arm) -> ElbowStack:
    """Check the centred shaft stack, from the joint midplane out to either end."""
    c, g = cat.load(), arm.arm
    b, clip, shim = c.bearings["688"], c.elbow_clip, c.shims["elbow"]
    t = c.sheets[g.sheet].thickness
    face = (g.core_sleeve + t + b.width) / 2
    start = g.elbow_groove - clip.width
    land = g.elbow_span / 2 - g.elbow_groove
    insertion = start - face - shim.thickness
    # Both clips against the outboard thrust walls. No bearing internal play.
    play = 2 * (insertion + clip.width - clip.thickness)
    thin = play + 2 * clip.thickness_minus
    margin = (b.inner_land - shim.outer) / 2
    tool_gap = (b.outer - g.elbow_tool) / 2
    if land < clip.min_land or not 0 < clip.groove < clip.shaft == b.bore:
        raise SpecError("elbow axle must support both retainers and match 688 bores")
    if insertion <= 0 or not 0 < clip.thickness <= clip.width:
        raise SpecError("elbow groove obstructed or too narrow to seat clip")
    if thin / 2 >= g.core_sleeve / 2 - arm.tube.outer / 2 - t:
        raise SpecError("elbow axial play can bring fork against fixed ear")
    if (
        margin <= 0
        or not b.inner_land < b.shield_bore < b.outer
        or shim.bore != b.bore
        or not b.bore < shim.outer < clip.groove + 2 * clip.band
    ):
        raise SpecError("elbow shim must bear on the inner race and clear the shield")
    # Bound a ring opened over the full shaft, with straight tips from outboard.
    reach = max(g.elbow_span / 2, g.core_sleeve / 2 + t + thin / 2) - start
    if (
        tool_gap <= 0
        or g.elbow_tool <= b.bore + 2 * clip.lug
        or not 0 < g.elbow_tip < clip.eye
        or g.elbow_reach < reach
        or (clip.groove + clip.lug - g.elbow_tip) / 2 <= b.bore / 2
    ):
        raise SpecError("elbow clip or plier access obstructed")
    return ElbowStack(face, start, land, insertion, play, thin, tool_gap, margin)


def _finish_ear(ear: Sheet, diameter: float) -> Sheet:
    """Keep the cut diameter with the finished pivot for the REAM layer."""
    pilot, *rest = ear.holes
    return replace(
        ear, holes=(replace(pilot, diameter=diameter, pilot=pilot.diameter), *rest)
    )


def _elbow_ring(clip: cat.Circlip, steel: float) -> Sheet:
    """Installed C profile. Lug sectors and eye angles approximate the vendor outline."""
    r = clip.groove / 2
    band, lug = r + clip.band, r + clip.lug

    def polar(radius, degrees):
        a = math.radians(degrees)
        return radius * math.cos(a), radius * math.sin(a)

    # Short arcs on the outside, then clockwise around the groove root.
    gap, shoulder = clip.lug_angles
    eye = (gap + shoulder) / 2
    edges = (
        (lug, gap),
        (lug, shoulder),
        (band, shoulder),
        (band, 90),
        (band, 180),
        (band, -90),
        (band, -shoulder),
        (lug, -shoulder),
        (lug, -gap),
        (r, -gap),
        (r, -90),
        (r, 180),
        (r, 90),
        (r, gap),
    )
    return Sheet(
        "A8",
        "",
        clip.thickness,
        steel,
        outline=tuple(polar(*p) for p in edges),
        arc_centres=tuple(
            (0, 0) if a[0] == b[0] else None
            for a, b in zip(edges, edges[1:] + edges[:1])
        ),
        holes=tuple(Hole(polar((r + lug) / 2, a), clip.eye) for a in (-eye, eye)),
    )


def _inner_race(arm: Arm, x: float, y: float, sign: str) -> Solid:
    b = cat.load().bearings["688"]
    return Solid(
        "inner" + sign,
        "tube",
        (b.inner_land / 2, b.bore / 2, b.width),
        (x, y, 0),
        "y",
        "steel",
        arm.materials["steel"].density,
    )


def _elbow_fixed(arm: Arm, x: float) -> list[Solid]:
    """Turn one shaft in five contiguous sections. Clip positions show maximum play."""
    c, g, s = cat.load(), arm.arm, elbow_stack(arm)
    clip, shim = c.elbow_clip, c.shims["elbow"]
    steel = arm.materials["steel"].density
    profile = _elbow_ring(clip, steel)

    def shaft(name, radius, length, centre):
        return Solid(
            name, "cylinder", (radius, length, 0), (x, centre, 0), "y", "steel", steel
        )

    out = [shaft("axle", clip.shaft / 2, 2 * s.groove_start, 0)]
    for side, sign in ((1, "+"), (-1, "-")):
        out.extend(
            [
                shaft(
                    "groove" + sign,
                    clip.groove / 2,
                    clip.width,
                    side * (s.groove_start + clip.width / 2),
                ),
                shaft(
                    "land" + sign,
                    clip.shaft / 2,
                    s.land,
                    side * (g.elbow_groove + s.land / 2),
                ),
                _inner_race(
                    arm, x, side * (s.bearing_face - c.bearings["688"].width / 2), sign
                ),
                Solid(
                    "shim" + sign,
                    "tube",
                    (shim.outer / 2, shim.bore / 2, shim.thickness),
                    (x, side * (s.bearing_face + shim.thickness / 2), 0),
                    "y",
                    "steel",
                    steel,
                ),
            ]
        )
        offset = g.elbow_groove - clip.thickness if side > 0 else -g.elbow_groove
        placed = Placed(profile, "XZ", offset, (x, 0))
        body = Solid(
            "retainer" + sign,
            "box",
            placed.size,
            placed.centre,
            "y",
            "steel",
            steel,
            placed,
        )
        out.append(with_mass(body, clip.mass))
    return out


def _elbow_items(arm: Arm) -> list[Fastener]:
    clip = cat.load().elbow_clip
    hold = "elbow (HOLD)"
    return [
        Fastener(
            f"Ø{clip.shaft * 1000:g} g6 × {arm.arm.elbow_span * 1000:g} ground steel shaft",
            1,
            hold
            + (
                ", machine two grooves"
                if arm.linkage_reference
                else ", buy pre-grooved to drawing or hold"
            ),
        ),
        Fastener("DIN 471 A8 external circlip", 2, hold),
        Fastener("shim elbow", 2, hold + ", inner races"),
        Fastener("641 retaining compound", 1, hold + ", outer races and one fixed ear"),
    ]


def elbow_sheet(arm: Arm, L: Layout) -> Sheet:
    """Identical tangent ears, match-reamed together on the pivot axis."""
    c, g = cat.load(), arm.arm
    sheet = c.sheets[g.sheet]
    pilot = c.bearings["688"].bore - sheet.seat_undersize
    holes = (
        Hole((0.0, 0.0), pilot, "seat", "match ream 8 H7, HOLD"),
        *L.elbow_clamp.holes(),
    )
    if arm.split.enabled:
        # The fixed ears point back along the tube, opposite the carrier X axis.
        holes = (
            Hole((0, 0), c.elbow_clip.shaft, "plain", "HOLD laser coupon"),
            *holes[1:],
        )
        holes += tuple(replace(h, at=(-h.at[0], h.at[1])) for h in support_holes(arm))
    return Sheet(
        "elbow_ear",
        g.sheet,
        sheet.thickness,
        arm.materials[sheet.material].density,
        # Tangents from a tube-diameter boss to the last bolt pad.
        *wrap(holes, g.edge, lands=((holes[0].at, L.outer),)),
        holes=holes,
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
        note += ", clear the journal screw heads"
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


def _split_fork_outline(arm, L, pivot_holes, floor):
    """Straight wrist edge at x=0, with tangent returns around the pivot."""
    edge = arm.arm.edge
    rear, front = L.core_x
    tab = min(arm.compact.bolts)
    top = arm.split.height + arm.arm.roll_tie
    bottom = floor - arm.compact.pad / 2 - arm.compact.travel - edge
    # Keep the entire bolt circle on the driven side. The short vertical
    # neck behind the boss clears the upper tube's first clamp screw.
    radius = max(
        math.hypot(*h.at) + max(edge, h.diameter / 2 + edge / 2) for h in pivot_holes
    )
    # External tangency of the hinge boss and the concave edge fillet.
    z = math.sqrt((radius + edge) ** 2 - edge**2)
    scale = radius / (radius + edge)
    origin = (0.0, 0.0)
    # Each vertex carries the centre of the following arc, or None for a line.
    path = (
        ((0.0, z), None),
        ((0.0, top), (front, top)),
        ((front, top + edge), None),
        ((rear, top + edge), (rear, top)),
        ((rear - edge, top), None),
        ((rear - edge, bottom + 3 * edge), None),
        ((tab, bottom + 3 * edge), (tab, bottom + 2 * edge)),
        ((tab - edge, bottom + 2 * edge), None),
        ((tab - edge, bottom + edge), (tab, bottom + edge)),
        ((tab, bottom), None),
        ((-radius - edge, bottom), (-radius - edge, bottom - edge)),
        ((-radius, bottom - edge), None),
        ((-radius, 0.0), origin),
        ((0.0, -radius), origin),
        ((radius, 0.0), origin),
        ((scale * edge, scale * z), (edge, z)),
    )
    return tuple(zip(*path, strict=True))


def fork_sheet(arm: Arm, L: Layout, *, tapped: bool = False) -> Sheet:
    c, g = cat.load(), arm.arm
    sheet = c.sheets[g.sheet]
    b = c.bearings["688"]
    m3, m6 = c.bolts["m3"], c.bolts["m6"]
    bolts = tuple(
        Hole(p, m3.tap_drill, "tap", "M3 tapped: core bolt")
        if tapped and not arm.split.enabled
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

    if not arm.linkage_reference:
        holes = holes[:1] + (_boss_holes(c) if tapped or arm.split.enabled else ())
        if arm.split.enabled:
            holes = (
                Hole(
                    (0, 0), b.outer, "plain", "HOLD laser coupon and bearing retention"
                ),
                *holes[1:],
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
    mount = roll.layout(arm, roll_belt(arm)) if arm.inner_drive else None
    if mount and not arm.linkage_reference and not arm.split.enabled:
        lands += tuple(
            ((x, mount.floor - arm.compact.pad / 2), g.edge + arm.compact.travel)
            for x in arm.compact.bolts
        )
    centres = ()
    if arm.split.enabled:
        if mount is None or arm.linkage_reference:
            raise SpecError("split fork requires the compact roll drive and elbow drum")
        points, centres = _split_fork_outline(arm, L, holes, mount.floor)
        outline = (points, 0.0)
        mid = sum(L.axle_x) / 2
        lower, upper = arm.split.web_relief
        holes += (
            Hole((mid, arm.split.height - g.roll_tie - 2 * g.edge), lower),
            Hole((mid, arm.split.height), upper),
        )
    else:
        outline = wrap(holes + bolts, g.edge, lands=lands)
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
    if mount:
        slots += tuple(
            _slot(
                x,
                mount.floor - arm.compact.pad / 2,
                m3.clearance,
                m3.clearance + 2 * arm.compact.travel,
            )
            for x in arm.compact.bolts
        )
    tapped = tapped and not arm.split.enabled
    return Sheet("fork_ear_tapped" if tapped else "fork_ear", g.sheet, sheet.thickness, arm.materials[sheet.material].density, *outline,
                 holes=holes, windows=slots, arc_centres=centres, note="-y, tap four M3 core holes" if tapped else "+y, four M3 clearance holes")  # fmt: skip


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
    outline, corners = wrap(holes, g.edge)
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
            f"{RING_BEARING} seat: open to {bearing.outer * 1000:g} H8 or bond",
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
    if not arm.linkage_reference:
        holes += (Hole(radial(gim.housing_holes.circle / 2, 225), m3.clearance),)
        offset = c.capstan.bracket[3]
        holes += tuple(
            Hole((i * w / 2, bottom + offset), m3.clearance) for i in (-1, 1)
        )
    return Sheet("turret_side", g.bend_sheet, sheet.thickness, arm.materials[sheet.material].density, outline,
                 arc_centres=centres, holes=holes, part_of="turret_u" if arm.linkage_reference else "")  # fmt: skip


def lift_side(arm: Arm, L: Layout) -> Sheet:
    side = side_sheet(arm, L)
    if arm.linkage_reference:
        return side
    # Omit the elbow-only diagonal tie and replace both deck holes.
    # Continuous cheek past the edge of the deck. Reuse the lower GIM
    # pattern for the pinion, with a separate three-point drum carrier.
    r = L.side_half
    z = -arm.capstan.lift_span
    top, bottom = (0, 0), (0, z)
    mount = tuple(replace(h, at=(h.at[0], z + h.at[1])) for h in side.holes[:-3])
    deck = L.base_z - arm.arm.shoulder_height - cat.load().capstan.bracket[3]
    feet = tuple(replace(h, at=(h.at[0], deck)) for h in side.holes[-2:])
    return replace(
        side,
        name="lift_side",
        outline=((r, z), (r, 0), (0, r), (-r, 0), (-r, z), (0, z - r)),
        arc_centres=(None, top, top, None, bottom, bottom),
        holes=mount + feet + lift_support_holes(arm),
    )


def base_sheet(arm: Arm, L: Layout) -> Sheet:
    c = cat.load()
    g = arm.arm
    sheet = c.sheets[g.bend_sheet]
    m3 = c.bolts["m3"]
    gim = c.motors["gim8108"]
    assert gim.output_holes and gim.boss
    w = g.turret_width / 2
    lo, hi = L.elbow_face - gim.boss[1], L.lift_face + gim.boss[1]
    brackets = ()
    if not arm.linkage_reference:
        leg, _, _, offset = c.capstan.bracket
        hi -= L.tb
        brackets = tuple(
            Hole((i * w / 2, y), m3.clearance)
            for i in (-1, 1)
            for y in (lo - offset, hi - offset)
        )
        lo -= leg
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
        holes=holes + (() if arm.split.enabled else brace_holes(arm)) + brackets,
        part_of="turret_u" if arm.linkage_reference else "",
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
        *([turret_flat(arm, L)] if arm.linkage_reference else []),
        _angle_panel(arm, "flat"),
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
    if arm.split.enabled:
        s = arm.split
        return Belt(
            s.pinion, 2 * s.pinion, s.centres, 2 * math.acos(s.pinion / s.centres)
        )
    stock = cat.load().roll
    pitch, _, length = stock.belt
    joint = arm.joints[arm.index["forearm_roll"]]
    teeth = stock.pinion
    if arm.inner_drive:
        d = cat.load().inner_drive
        length, teeth = d.length, d.pinion
    small = teeth * pitch / math.tau
    large = small * joint.ratio
    if teeth * joint.ratio % 1 or large < small:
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
        holes = (
            Hole(
                (0, 0),
                c.bearings[RING_BEARING].outer,
                "seat",
                f"{RING_BEARING} envelope",
            ),
        )
    journal = c.roll.journal_bearing
    race = c.bearings[journal]
    if arm.hollow:
        if race.bore <= 2 * L.outer or race.outer + 0.002 > 2 * min(w, b) + 1e-9:
            raise SpecError("thin roll bearing needs a journal and plate land")
        holes = (
            Hole(
                (0, 0),
                race.outer,
                "clearance",
                f"{journal} laser opening HOLD fit and retention",
            ),
        )
    # The through-tube drive puts the case between the two bearings.
    supports_servo = not rear if arm.rear.active else rear
    if arm.inner_drive:
        supports_servo = False
        holes = (
            Hole(
                (0, 0),
                race.outer,
                "seat",
                f"finish {journal} housing HOLD",
                race.outer - arm.compact.pilot,
            ),
        )
    if arm.split.enabled:
        holes = (Hole((0, 0), arm.tube.outer),)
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
        "roll_plate" if arm.inner_drive else ("roll_back" if rear else "roll_front"),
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
        note="HOLD bonded fixed tube saddle, check fit and peel"
        if arm.split.enabled
        else f"HOLD match finish Ø{race.outer * 1000:g} H7, check lands and bond"
        if arm.inner_drive
        else "HOLD through-cuts only, verify bearing fit and retention"
        if arm.hollow
        else "HOLD trial tabs, tap M4, shaft hole clearance only",
    )


def _roll_jackshaft(
    arm: Arm, x: float, z: float, solids: list[Solid], items: list[Item]
) -> None:
    """Belt plane through the tooth face. Both hubs point away from the servo."""
    c = cat.load()
    r = c.roll
    bearing = c.bearings[r.shaft_bearing]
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
                    f"roll_bearing{i}",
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
                f"Ø{2 * bore * 1000:g} g6 × {r.jackshaft * 1000:g} ground steel shaft",
                1,
                "roll HOLD, cut to coupling fit from the elbow shaft's bar",
            ),
            Item(
                f"bearing {r.shaft_bearing}",
                2,
                "roll HOLD, outboard carrier and retention pending",
            ),
            Fastener(
                f"C047 matching horn and Ø{2 * bore * 1000:g} mm shaft coupling HOLD",
                1,
                "check horn pattern and axial room",
            ),
        ]
    )


def _raised_drive(
    arm: Arm, L: Layout, belt: Belt, solids: list[Solid], items: list[Item]
):
    c, g = cat.load(), arm.arm
    stock = c.roll
    height = arm.links["elbow_hub"].end[2]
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


def _roll_fixed(arm: Arm, L: Layout, solids: list[Solid], items: list[Item]) -> None:
    c, g = cat.load(), arm.arm
    stock = c.roll
    height = arm.links["elbow_hub"].end[2]
    width, depth, pitch = stock.block
    for i, x in enumerate(_plate_faces(arm, L)):
        mount = _roll_mount(arm, L, i == 0)
        solids.append(
            _sheet(
                ("roll_back" if i == 0 else "roll_front")
                if arm.inner_drive
                else mount.name,
                Placed(mount, "YZ", x, (0, height), mirror_v=g.roll_above),
                mount.density,
            )
        )
        if arm.split.enabled:
            continue
        if arm.rear.active or arm.hollow:
            race = c.bearings[c.roll.journal_bearing if arm.hollow else RING_BEARING]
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
    _, belt_width, belt_length = stock.belt
    if arm.inner_drive:
        roll.fixed(arm, belt, solids, items)
        m = roll.layout(arm, belt)
        belt_length = c.inner_drive.length
        m3 = c.bolts["m3"]
        length = cat.pick(m3.lengths, L.t + 3 * m3.diameter)
        if length >= L.t + L.fork_inner:
            raise SpecError("opposed roll cradle screws overlap")
        items.append(bolt_item("m3", length, 4, "roll cradle HOLD"))
        for side in (1, -1):
            for i, bx in enumerate(arm.compact.bolts):
                face = side * (L.fork_inner + L.t)
                solids.extend(
                    _m3_screw(
                        f"roll_mount{side}_{i}_",
                        (bx, face, m.floor - arm.compact.pad / 2),
                        face - side * length,
                        m3.mass(length),
                    )
                )
    else:
        _raised_drive(arm, L, belt, solids, items)
    count = sum(p.motor == "sts3215" for p in arm.links["forearm"].parts)
    if count:
        items.append(Item("STS3215 C047 12 V", count, "wrist and grip"))
    items.extend(
        [
            Item("STS3215 C047 12 V", 1, "fork roll"),
            Fastener(
                "Opposed roll cords HOLD"
                if arm.split.enabled
                else f"B&B HTD {belt_length * 1000:g}-{stock.belt[0] * 1000:g}M-{belt_width * 1000:02g} HOLD",
                1,
                "roll drive HOLD",
            ),
        ]
    )
    points = core_points(arm, L)
    if arm.split.enabled:
        items.append(
            Item("M3 through stud and two nuts HOLD", len(points), "fork core")
        )
    else:
        items.append(bolt_item("m3", L.core_bolt, len(points), "fork core, tap -y ear"))
    face = L.fork_inner + L.t
    for i, (x, z) in enumerate(points):
        prefix = f"core{i}_"
        solids.append(_sleeve(arm, prefix + "support", x, z, g.core_sleeve))
        if arm.split.enabled:
            from robot.arm.split.shoulder import through_tie

            solids.extend(through_tie(arm, prefix, x, z, -face, face, c.bolts["m3"]))
            continue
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
    stock = c.roll
    race = c.bearings[stock.journal_bearing]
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
    if arm.inner_drive:
        roll.rotor(arm, roll_belt(arm), solids, items)
        items.append(
            Fastener(
                f"wrapped steel shim {(race.bore / 2 - L.outer) * 1000:g} × {race.width * 1000:g} mm HOLD",
                2,
                "bond and check runout",
            )
        )
        return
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
                f"tube to {stock.journal_bearing}, verify shim stock, seam, bonding and retention",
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
            Item("spring cassette and guide HOLD", 1, "rear hub"),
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
        if arm.split.enabled and clamp is L.shoulder:
            seat = -L.outer - 1.5 * L.t
            solids.extend(
                _m3_screw(prefix, (x, seat, z), seat + clamp.bolt, m3.mass(clamp.bolt))
            )
            solids.append(
                Solid(
                    prefix + "nut",
                    "tube",
                    (m3.nut[0] / math.sqrt(3), m3.diameter / 2, m3.nyloc),
                    (x, clamp.head_face + m3.nyloc / 2, z),
                    "y",
                    "steel",
                    _density(arm, "steel"),
                )
            )
            continue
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
        back = strap_sheet(arm, L.shoulder, "shoulder_strap", lift=arm.split.enabled)
        clamp = L.shoulder
        if mounted:
            # Extend the strap past the journal on each side that carries a line.
            eye = Hole((arm.balance.lift_eye, 0), c.bolts["m3"].clearance)
            outline, corners = wrap(clamp.holes() + (eye,), arm.arm.edge)

            def with_eye(strap: Sheet) -> Sheet:
                return replace(
                    strap, outline=outline, corners=corners, holes=strap.holes + (eye,)
                )

            lanes = arm.balance.lift.lanes
            if any(y >= 0 for y in lanes):
                lift = with_eye(lift)
            if any(y < 0 for y in lanes):
                back = with_eye(back)
        clamp_tube(clamp, lift, back, "strap")
        land = R + t
        solids.append(
            _sheet("plate+", _placed(plate_sheet(arm, L), x0, inward, land), alu)
        )
        if not arm.linkage_reference:
            # Carry the elbow loop's reaction into the other turret side.
            plate = plate_sheet(arm, L)
            if arm.split.enabled:
                half = t / 2
                plate = replace(
                    plate,
                    stock=arm.capstan.adapter,
                    thickness=half,
                    name="return_plate",
                )
                solids.append(
                    _sheet("plate_seat", _placed(plate, x0, inward, -land - half), alu)
                )
                holes = tuple(
                    replace(h, diameter=arm.arm.head_clearance)
                    if h in L.shoulder.holes()
                    else h
                    for h in plate.holes
                )
                plate = replace(plate, name="return_relief", holes=holes)
            solids.append(_sheet("plate-", _placed(plate, x0, inward, -land - t), alu))
            module = arm.capstan
            hub = _module_sheet(
                arm,
                "drum_hub",
                module.rim,
                module.hub_diameter,
                (Hole((0, 0), module.bore, "plain"), *_boss_holes(c)),
            )
            for i in range(module.return_discs):
                solids.append(
                    _sheet(
                        f"return_hub{i}",
                        _placed(hub, x0, inward, -land - t - (i + 1) * hub.thickness),
                        alu,
                    )
                )
            items.append(
                Item("M3 return journal clamp and nuts", 6, "lift return HOLD")
            )
            return Build(solids, items, cross_holes)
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
        if not arm.split.enabled:
            ear = _finish_ear(ear, c.elbow_clip.shaft)
        clamp_tube(L.elbow_clamp, ear, ear, "ear")
        solids.extend(_elbow_fixed(arm, x0))
        items.extend(_elbow_items(arm))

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

    elif hub.kind == "socket" and arm.split.enabled:
        roll.rotor(arm, roll_belt(arm), solids, items)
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
            bearing = c.bearings["688"]
            fork = _finish_ear(fork_sheet(arm, L, tapped=side < 0), bearing.outer)
            y_lo = L.fork_inner if side > 0 else -L.fork_inner - t
            solids.append(_sheet(name, _placed(fork, x0, 1.0, y_lo), alu))
            # Keep the catalogue mass across the stationary race and the rotating pack.
            race = _inner_race(arm, x0, y_lo + t / 2, name[-1])
            seat = Solid(
                name + "_bearing",
                "tube",
                (bearing.outer / 2, bearing.shield_bore / 2, bearing.width),
                (x0, y_lo + t / 2, 0.0),
                "y",
                "steel",
                0.0,
            )
            solids.append(with_mass(seat, bearing.mass - race.mass))
        items.append(Fastener("bearing 688", 2, where + ": elbow pin (HOLD)"))
        _roll_fixed(arm, L, solids, items)
        if not arm.linkage_reference:
            return Build(solids, items, cross_holes)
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
    """Lift and elbow drives and side plates in the turret frame."""
    L = layout(arm)
    c = cat.load()
    gim = c.motors["gim8108"]
    assert gim.boss
    turret = arm.links["turret"]
    axis_at = turret.end
    motor_name = next(j.motor for j in arm.joints if j.link == "upper_arm")
    lift = Part((axis_at[0], L.lift_face, axis_at[2]), motor=motor_name, axis="-y")
    elbow = Part((axis_at[0], L.elbow_face, axis_at[2]), motor=motor_name, axis="y")
    if not arm.linkage_reference:
        lift = replace(lift, at=add(lift.at, (0, 0, -arm.capstan.lift_span)))
    solids = motor_solids(arm, motor_name, lift, "lift_motor") + motor_solids(
        arm, motor_name, elbow, "elbow_motor"
    )
    if not arm.linkage_reference:
        for prefix, motor, side in (("lift", lift, 1), ("elbow", elbow, -1)):
            solids.extend(capstan_pinion(arm, prefix, motor.at[0], motor.at[2], side))
        solids.extend(capstan_support(arm, True))
    bent = _density(arm, c.sheets[arm.arm.bend_sheet].material)
    side, base = side_sheet(arm, L), base_sheet(arm, L)
    positive = lift_side(arm, L)
    if arm.split.enabled:
        from robot.arm.split import shoulder

        positive = shoulder.cheek(arm, L, positive, True)
        side = shoulder.cheek(arm, L, side, False)
    solids.append(
        _sheet(
            "side+",
            Placed(
                positive,
                "XZ",
                L.lift_face + gim.boss[1] - L.tb,
                (axis_at[0], axis_at[2]),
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
            2 * gim.housing_holes.count
            if arm.linkage_reference
            else gim.housing_holes.count + gim.housing_holes.count // 2,
            "turret sides to the GIM housings",
        ),
        bolt_item("m3", balance_mount(arm).bolt, 6, "turret base to the pan motor"),
    ]
    if not arm.linkage_reference:
        leg, width, t, _ = c.capstan.bracket
        for i in (-1, 1):
            for side in (-1, 1):
                x = i * arm.arm.turret_width / 4
                # On +Y the foot sits under the deck, pointing inward.
                y = (L.lift_face - L.tb if side > 0 else -L.elbow_face) + gim.boss[1]
                z = L.base_z if side > 0 else L.base_z + L.tb
                for j, (height, depth) in enumerate(((t, leg), (leg - t, t))):
                    solids.append(
                        Solid(
                            f"angle_{side}_{i}_{j}",
                            "box",
                            (width, depth, height),
                            (x, side * y - depth / 2, z - side * (j * t + height / 2)),
                            "x",
                            "aluminium",
                            _density(arm, "aluminium"),
                        )
                    )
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
    """Pan spacer for the split box or the adjustable frame deck."""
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
    if arm.split.enabled:
        # Retain the pan boss stack height without carrying the spring frame on it.
        face = c.motors["gim8108"].boss
        assert face
        pad = replace(
            _flat(arm, "pan_pad", (), base.holes[: boss.count], "Pan boss spacer"),
            disc=face[0],
        )
        box = arm.split.shoulder
        return BalanceMount(pad, screw, screw - stack, box.bottom + box.eye, 0, (0, 0))
    # Keep a narrow spine under the U. Widen for the two motor feet and rails.
    x, y, h = drive.motor
    w = arm.arm.turret_width / 2
    nose = -b.rear + x / 2 + arm.arm.edge
    back = -b.spring_back - b.support_gap - arm.arm.edge
    lanes = (b.lift.lane, b.crank.lane)
    side = max(map(abs, lanes)) + y / 2 + arm.arm.edge
    outline = (
        (back, -side),
        (nose, -side),
        (nose + w, -w),
        (w, -w),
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
        holes=(base.holes if arm.linkage_reference else base.holes[:-4])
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
    """Box frame or adjustable hardware, in turret coordinates."""
    L, b = layout(arm), arm.balance
    z = L.base_z
    plate = mount.plate
    out = [_sheet(plate.name, Placed(plate, "XY", z - plate.thickness), plate.density)]
    if arm.split.enabled:
        from robot.arm.split import shoulder

        return out + list(shoulder.hardware(arm, L))
    d = replace(cat.load().adjuster, length=b.screw_length)
    for name, spring in (("lift", b.lift), ("crank", b.crank)):
        y = spring.lane
        x = -b.rear
        h = d.motor[2]
        centre = z + h + d.length / 2
        guide = d.guide_width
        out.append(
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
            )
        )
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
        middle = (b.lift.lane + b.crank.lane) / 2
        out.append(
            Solid(
                name + "_axle",
                "cylinder",
                (bolt.diameter / 2, span, 0),
                (x, middle, arm.arm.shoulder_height + height),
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


def brace_holes(arm: Arm) -> tuple[Hole, ...]:
    y = arm.frame.foot_y + cat.load().sheets[arm.arm.web_sheet].thickness
    return tuple(
        Hole(
            (arm.frame.brace_x, v),
            cat.load().bolts["m4"].clearance,
            note="web to U angle",
        )
        for v in (-y, y)
    )


def deck_holes(arm: Arm) -> tuple[Hole, ...]:
    b, s = arm.balance, arm.frame
    web = s.foot_y + cat.load().sheets[arm.arm.web_sheet].thickness
    return tuple(
        Hole((x, y), cat.load().bolts["m4"].clearance, note="angle foot")
        for x, y in (
            (-b.spring_back, web),
            (-b.spring_back, -web),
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


def frame(arm: Arm, L: Layout) -> list[Solid]:
    """Twin centre webs transfer the spring and guide loads to the deck."""
    b, s, g = arm.balance, arm.frame, arm.arm
    c = cat.load()
    floor = L.base_z - g.shoulder_height
    high = b.return_height
    rear = -b.spring_back
    axle = rear + b.pulley
    guide = -b.rear - b.guide_offset
    edge = g.edge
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
        (guide + 2 * edge, top),
        (back, top),
    )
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
    return out


def pan_flange_radius(arm: Arm) -> float:
    stock = cat.load()
    pattern = stock.motors["gim8108"].housing_holes
    assert pattern
    return (pattern.circle + stock.bolts["m3"].clearance) / 2 + stock.sheets[
        arm.arm.sheet
    ].min_edge


def pan_tie_length(arm: Arm) -> float:
    # Flush head to the tapped flange, leaving one thread below the motor.
    return arm.frame.pan_rise + layout(arm).t - cat.load().bolts["m6_csk"].pitch


def stationary(arm: Arm) -> list[Solid]:
    f = arm.frame
    stock = cat.load()
    tie = stock.bolts["m6_csk"]
    holes = ()
    if f.pan_rise:
        holes = circle_holes(
            f.pan_ties,
            f.pan_tie_circle,
            tie.clearance,
            note="Countersink underside flush",
        )
    base = replace(
        _flat(arm, "ground", (), holes, "HOLD verify bench anchors and countersinks"),
        disc=2 * f.base_half,
    )
    out = [_sheet("plate", Placed(base, "XY", -base.thickness), base.density)]
    if not f.pan_rise:
        return out

    pattern = stock.motors["gim8108"].housing_holes
    assert pattern
    motor = circle_holes(pattern.count, pattern.circle, stock.bolts["m3"].clearance)
    taps = circle_holes(
        f.pan_ties, f.pan_tie_circle, tie.tap_drill, "tap", "M6 pedestal tie"
    )
    flange = replace(
        _flat(
            arm, "pan_flange", (), motor + taps, "HOLD verify pan rear mounting pattern"
        ),
        disc=2 * pan_flange_radius(arm),
    )
    length = f.pan_rise - flange.thickness
    outer, inner = f.pan_tube
    if not (
        f.pan_tie_circle + tie.diameter
        < inner
        < outer
        < pattern.circle - stock.bolts["m3"].head[0]
        and length > 0
    ):
        raise SpecError("invalid pan pedestal")
    out.append(
        Solid(
            "pan_pedestal",
            "tube",
            (outer / 2, inner / 2, length),
            (0, 0, length / 2),
            "z",
            "aluminium",
            flange.density,
        )
    )
    out.append(_sheet("pan_flange", Placed(flange, "XY", length), flange.density))
    # Model exposed shanks. Countersinks and threaded engagement are
    # finishing operations, included in the full fastener mass.
    for i, hole in enumerate(holes):
        shank = Solid(
            f"pan_tie{i}",
            "cylinder",
            (tie.diameter / 2, length, 0),
            (*hole.at, length / 2),
            "z",
            "steel",
            _density(arm, "steel"),
        )
        out.append(with_mass(shank, tie.mass(pan_tie_length(arm))))
    return out


def balance_items(arm: Arm) -> list[Item]:
    """Frame hardware. Socket heads from the kit, sized on the modelled
    stacks, so that the rows merge with the arm's. Only the guide ties and
    the shared return axle wait for the guide brackets."""
    b, c, L = arm.balance, cat.load(), layout(arm)
    d, m3, m4 = c.adjuster, c.bolts["m3"], c.bolts["m4"]
    angle = c.sheets[arm.frame.angle_sheet].thickness
    web = c.sheets[arm.arm.web_sheet].thickness
    if arm.split.enabled:
        lanes = b.lift.count + b.crank.count
        out = [
            Item(f"Ø{b.pulley * 2000:g} pitch pulley", lanes, "fixed guides"),
            Item(
                "Equal printed capstans and two opposed anchored cords HOLD",
                1,
                "elbow hub to shoulder follower, verify journal and tension",
            ),
            Item(
                f"Ø{b.pulley * 2000:g} return bore Ø{arm.split.shoulder.shaft * 1000:g} HOLD",
                lanes,
                "shared upper tie",
            ),
            Fastener(
                "Stock cross tube and M6 through stud HOLD",
                2,
                "retain ribs and pulleys axially",
            ),
            Fastener("M6 locknuts HOLD", 4, "box cheeks"),
            Fastener("M4 shoulder axle HOLD", lanes, "front sheaves on through ribs"),
            Fastener("M3 clevis with cable end", 2 * lanes, "spring anchors"),
            Fastener(
                "Adjustable line termination HOLD", lanes, "trim to measured spring"
            ),
            Fastener("M3 washer", round(6 * b.washer / m3.washer[1]), "deck"),
        ]
    else:
        foot = cat.pick(m3.lengths, L.t + 0.6 * d.flange_depth)
        if foot >= L.t + d.flange_depth:
            raise SpecError("stepper foot screws bottom out in the flange")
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
            bolt_item("m3", foot, 8, "deck stepper feet, verify flange thread depth"),
            Fastener(
                "M3 low head TBD",
                8,
                "moving cheeks, verify rear clearance",
                pending=True,
            ),
            Fastener("M3 clevis with cable end", 4, "spring anchors"),
            Fastener(
                "Adjustable line termination HOLD",
                2,
                "allow measured spring trim and extra line for terminations",
            ),
            Fastener(
                "M4 axle, nuts and spacing sleeves HOLD",
                3,
                "web guide ties and shared return, await the guide brackets",
                pending=True,
            ),
            Fastener("M3 washer", round(6 * b.washer / m3.washer[1]), "deck"),
        ]
    # Through-bolts with a nyloc and at least one pitch proud of it. The
    # rear angle feet hang under the deck, so their tips sweep over the
    # ground plate with the pan.
    stacks = (
        []
        if arm.split.enabled
        else [
            (angle + L.t, 2, "rear angle feet"),
            (angle + L.tb + L.t, 2, "brace angle feet through the U floor"),
            (2 * (angle + web), 2, "web ties between the angle rises"),
        ]
    )
    if not arm.split.enabled:
        stacks.append(
            (angle + d.guide_width, 2, "moving sheave axles HOLD, check the cantilever")
        )
    for stack, qty, where in stacks:
        length = cat.pick(m4.lengths, stack + m4.nyloc + m4.pitch)
        if length - stack >= L.base_z - L.t:
            raise SpecError("balance frame bolt reaches the ground plate")
        out.append(bolt_item("m4", length, qty, where))
        out.append(Fastener("nut m4 nyloc", qty, where))
    for name, p in (("lift", b.lift), ("crank", b.crank)):
        if name == "crank" and not (arm.linkage_reference or arm.split.enabled):
            continue
        k = p.stock
        out.extend(
            [
                Item(
                    f"McMaster {p.part} extension HOLD {k.rate / 1000:g} N/mm, initial {k.initial:g} N, free {k.free * 1000:g} mm, OD {k.outer * 1000:g} mm, max {k.max_length * 1000:g} mm / {k.max_load:g} N",
                    p.count,
                    name,
                ),
                Item(
                    f"Ø{b.cable_radius * 2000:g} mm line, nominal working length {p.cable * 1000:g} mm",
                    p.count,
                    name,
                ),
            ]
        )
    return out


def carriage(arm: Arm, lane: float, height: float) -> Placed:
    """Inboard cheek, leaving the transfer strand in its own plane."""
    c, b = cat.load(), arm.balance
    guide = -b.rear - b.guide_offset
    stock = arm.frame.angle_sheet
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
        if not arm.split.enabled:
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
                    with_mass(
                        nut, b.carriage_mass - pulley.mass - axle.mass - beam.mass
                    ),
                ]
            )
        # The eye-to-eye length includes the hooks. Leave room for the
        # lower clevis tab inside the hook instead of filling it with coil.
        hook = arm.arm.edge + arm.split.shoulder.running if arm.split.enabled else 0
        length = slide.pull(0).length - 2 * hook
        foot = arm.arm.shoulder_height + slide.bottom + hook
        for i, lane in enumerate(s.lanes):
            spring = Solid(
                (f"{name}{i}" if s.count > 1 else name) + "_spring",
                "cylinder",
                (s.outer / 2, length, 0),
                (-b.spring_back, lane, foot + length / 2),
                "z",
                "steel",
                1,
            )
            out.append(with_mass(spring, s.stock.mass))
    return out


def _angle_panel(arm: Arm, face: str) -> Sheet:
    """Single 90° bend, outside dimensions. Place the holes from the
    outer corner in the assembly and from the free edges in the flat."""
    c, s = cat.load(), arm.frame
    stock = c.sheets[s.angle_sheet]
    t = stock.thickness
    half = s.angle_width / 2
    name = "web_angle"
    span = s.angle_length
    upright = s.angle_height
    hole = c.bolts["m4"].clearance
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
        holes = (Hole((0, tie), hole, note="angle tie"),)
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
        qty=4,
        part_of="" if flat else name,
        note=f"bend 90°, inside R{t * 1000:g} mm, K {stock.k_factor:g}",
    )


def angle_feet(arm: Arm, L: Layout) -> list[Solid]:
    out = []
    for i, h in enumerate(brace_holes(arm) + deck_holes(arm)):
        x, y = h.at
        sign = 1 if y > 0 else -1
        base = L.base_z + (L.tb if x == arm.frame.brace_x else 0)
        edge = y - sign * arm.frame.foot_y
        sole = _angle_panel(arm, "sole")
        rise = _angle_panel(arm, "rise")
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


def _module_sheet(
    arm: Arm, name: str, stock: str, diameter: float, holes, *, windows=()
):
    blank = cat.load().sheets[stock]
    return Sheet(
        name,
        stock,
        blank.thickness,
        _density(arm, blank.material),
        disc=diameter,
        holes=tuple(holes),
        windows=windows,
    )


def lift_return(arm):
    c = arm.capstan
    return (
        layout(arm).shoulder.head_face
        + (c.return_discs - 1) * cat.load().sheets[c.rim].thickness
    )


def lift_fastener(arm: Arm):
    c = arm.capstan
    stock = cat.load()
    gim = stock.motors["gim8108"]
    assert gim.boss and gim.housing_holes
    plate = layout(arm)
    inner = c.plane - (c.width + c.journal_length + plate.t) / 2
    stack = plate.lift_face + gim.boss[1] - inner + c.lift_washer
    m3 = stock.bolts["m3"]
    length = cat.pick(m3.lengths, stack + m3.diameter)
    if length - stack > gim.housing_holes.depth - m3.pitch:
        raise SpecError("lift mounting screw bottoms out")
    return length, inner


def capstan_pinion(arm: Arm, name: str, x: float, z: float, side: int):
    """The removable sleeve and laser-cut motor adapter, in the turret frame."""
    c = arm.capstan
    plane = c.plane if side > 0 else elbow_plane(arm)
    stock = cat.load()
    b = stock.bearings["6708"]
    holes = (Hole((0, 0), c.bore, "plain"), *_boss_holes(stock))
    sleeve = Sheet(
        "capstan_pinion",
        "",
        c.width,
        _density(arm, "aluminium"),
        disc=2 * c.pinion - c.cord + 2 * c.depth,
        holes=holes,
        note="Turn helical groove per pinion profile",
    )
    journal = replace(
        sleeve, name="pinion_journal", thickness=c.journal_length, disc=b.bore
    )
    adapter = _module_sheet(arm, "pinion_adapter", c.adapter, b.bore, holes)
    if arm.split.enabled:
        sleeve = replace(
            sleeve,
            density=arm.materials["petg"].density,
            note="Printed RH groove, fit only",
        )
        journal = replace(journal, density=sleeve.density)
    face = plane + c.width / 2 + c.journal_length
    from robot.arm.capstan import groove_volume

    for part, centre in ((sleeve, plane), (adapter, face + adapter.thickness / 2)):
        solid = _sheet(
            name + "_" + part.name,
            Placed(part, "XZ", side * centre - part.thickness / 2, (x, z)),
            part.density,
        )
        if part is sleeve:
            solid = with_mass(solid, solid.mass - part.density * groove_volume(c))
            if arm.split.enabled:
                solid = replace(solid, material="petg")
        yield solid
    # The return half of the motor bolt circle ties the two bearing plates.
    # The lower rear quadrant stays clear over the full lift sweep.
    gim = stock.motors["gim8108"]
    bolts = circle_holes(
        gim.housing_holes.count,
        gim.housing_holes.circle,
        stock.bolts["m3"].clearance,
        start=math.pi / 8,
    )
    if side > 0:
        # Symmetric support below the pinion. All four ties engage the motor.
        bolt_row = tuple(h for h in bolts if h.at[1] < 0)
    else:
        bolt_row = tuple(h for h in bolts if h.at[0] < 0 and h.at[1] < 0)
        bolt_row += (
            Hole(
                radial(gim.housing_holes.circle / 2, 225), stock.bolts["m3"].clearance
            ),
        )
    mount = stock.sheets[arm.arm.sheet]
    holes = (Hole((0, 0), b.outer, "plain"), *bolt_row)
    plate = Sheet(
        "lift_pinion_support" if side > 0 else "pinion_support",
        arm.arm.sheet,
        mount.thickness,
        _density(arm, mount.material),
        *wrap(holes, arm.arm.edge),
        holes=holes,
    )
    stations = [
        (i, side * (plane + sign * (c.width + c.journal_length) / 2))
        for i, sign in enumerate((-1, 1))
    ]
    if side < 0:
        stations.append((2, -lift_return(arm)))
    for i, y in stations:
        # The third support carries the lift hub independently of the pinion.
        for part in (plate,) if i == 2 else (journal, plate):
            solid = _sheet(
                f"{name}_{part.name}{i}",
                Placed(part, "XZ", y - part.thickness / 2, (x, z)),
                part.density,
            )
            yield (
                replace(solid, material="petg")
                if arm.split.enabled and part is journal
                else solid
            )
        yield with_mass(
            Solid(
                f"{name}_bearing{i}",
                "tube",
                (b.outer / 2, b.bore / 2, b.width),
                (x, y, z),
                "y",
                "steel",
                0,
            ),
            b.mass,
        )
    if side > 0:
        # Continue the lower housing bolts through both carriers and cheek.
        start = plane + (c.width + c.journal_length + plate.thickness) / 2
        end = layout(arm).lift_face + gim.boss[1] - layout(arm).tb
        if end <= start:
            raise SpecError("lift pinion support fouls motor cheek")
        bolt, inner = lift_fastener(arm)
        m3 = stock.bolts["m3"]
        for i, h in enumerate(bolt_row):
            # End the visible shank at the housing. Thread mass is included.
            under = inner - c.lift_washer
            grip = end + layout(arm).tb - under
            for piece, radius, length, centre, mass in (
                (
                    "shank",
                    m3.diameter / 2,
                    grip,
                    under + grip / 2,
                    m3.mass_per_metre * bolt,
                ),
                (
                    "head",
                    m3.head[0] / 2,
                    m3.head[1],
                    under - m3.head[1] / 2,
                    m3.head_mass,
                ),
            ):
                yield with_mass(
                    Solid(
                        f"lift_tie_{piece}{i}",
                        "cylinder",
                        (radius, length, 0),
                        (x + h.at[0], centre, z + h.at[1]),
                        "y",
                        "steel",
                        0,
                    ),
                    mass,
                )
            yield Solid(
                f"lift_tie_washer{i}",
                "tube",
                (m3.washer[0] / 2, h.diameter / 2, c.lift_washer),
                (x + h.at[0], under + c.lift_washer / 2, z + h.at[1]),
                "y",
                "steel",
                _density(arm, "steel"),
            )
            yield Solid(
                f"lift_mount_spacer{i}",
                "tube",
                (stock.spacers["m3"].outer / 2, h.diameter / 2, end - start),
                (x + h.at[0], (start + end) / 2, z + h.at[1]),
                "y",
                "aluminium",
                _density(arm, "aluminium"),
            )
    if side < 0:
        start = lift_return(arm) + plate.thickness / 2
        end = plane - (c.width + c.journal_length + plate.thickness) / 2
        if arm.split.enabled and (
            end <= start
            or plane
            - c.width / 2
            - c.journal_length
            - lift_return(arm)
            - stock.sheets[c.rim].thickness
            <= stock.bolts["m3"].head[1]
        ):
            raise SpecError("insufficient shoulder clearance for pinion screw heads")
        for i, h in enumerate(bolt_row):
            yield Solid(
                f"return_tie{i}",
                "tube",
                (stock.spacers["m3"].outer / 2, h.diameter / 2, end - start),
                (x + h.at[0], -(start + end) / 2, z + h.at[1]),
                "y",
                "aluminium",
                _density(arm, "aluminium"),
            )
    for i, h in enumerate(bolt_row):
        length = c.width + c.journal_length - plate.thickness
        yield Solid(
            f"{name}_pillar{i}",
            "tube",
            (stock.spacers["m3"].outer / 2, h.diameter / 2, length),
            (x + h.at[0], side * plane, z + h.at[1]),
            "y",
            "aluminium",
            _density(arm, "aluminium"),
        )


def capstan_drum(arm: Arm, side: int):
    """Common split drum with one fixed and one adjustable cheek."""
    c = arm.capstan
    plane = c.plane if side > 0 else elbow_plane(arm)
    stock = cat.load()
    t = stock.sheets[c.rim].thickness
    outer = 2 * c.drum - c.cord
    bore = Hole((0, 0), c.bore, "plain")
    holes = _boss_holes(stock)
    # Tangential slots permit the relative rotation before locking.
    radius = math.hypot(*holes[0].at)
    arc = c.stroke / c.screw_radius

    def slot(h):
        angle = math.atan2(h.at[1], h.at[0])
        p, q = (radial(radius, math.degrees(angle + a)) for a in (-arc / 2, arc / 2))
        return Sheet("", "", t, 0, *wrap((Hole(p, h.diameter), Hole(q, h.diameter)), 0))

    # Open the fourth window to the circumference. Tangent arcs keep the
    # live cable off a sharp corner where it enters the sensor pocket.
    r, w, f = outer / 2, c.cord, c.anchor
    x = w + f
    z = -math.sqrt((r - f) ** 2 - x * x)
    root = -c.window_radius - math.sqrt((c.window / 2) ** 2 - w * w)
    if z >= root:
        raise SpecError("no land between exit fillet and cell pocket")
    q, h = x * r / (r - f), z * r / (r - f)
    p = c.window / 2
    k = c.window_radius
    outline = (
        (q, h),
        (r, 0),
        (0, r),
        (-r, 0),
        (-q, h),
        (-w, z),
        (-w, root),
        (-p, -k),
        (0, p - k),
        (p, -k),
        (w, root),
        (w, z),
    )
    centres = ((0, 0),) * 4 + ((-x, z), None) + ((0, -k),) * 4 + (None, (x, z))
    windows = circle_holes(4, 2 * c.window_radius, c.window, "plain")[:3]
    if side > 0:
        # Clock the outlet independently of the six fasteners. Put the
        # adjuster below and divide the other arc between the reliefs.
        from robot.arm.split.drive import rotate

        angle = c.lift_index + 90
        outline = tuple(rotate(p, angle) for p in outline)
        centres = tuple(rotate(p, angle) if p else None for p in centres)
        step = (270 - c.lift_index) / 3
        if 2 * k * math.sin(math.radians(min(angle, step) / 2)) <= c.window:
            raise SpecError("lift drum windows overlap")
        windows = tuple(
            Hole(radial(k, c.lift_index + i * step), c.window, "plain")
            for i in (1, 2, 3)
        )
    fixed = _module_sheet(arm, "drum_fixed", c.rim, outer, (bore, *holes, *windows))
    adjustable = _module_sheet(
        arm,
        "drum_adjustable",
        c.rim,
        outer,
        (bore, *windows),
        windows=tuple(slot(h) for h in holes),
    )
    fixed, adjustable = (
        replace(part, disc=0, outline=outline, arc_centres=centres)
        for part in (fixed, adjustable)
    )
    if side > 0:
        fixed = replace(fixed, name="lift_fixed")
        adjustable = replace(adjustable, name="lift_adjustable")
    if side < 0 and arm.split.enabled:
        from robot.arm.split.drive import outlets, sector

        a, b = outlets(arm)
        fixed, adjustable = sector(fixed, a, c.window), sector(adjustable, b, c.window)
    hub = _module_sheet(arm, "drum_hub", c.rim, c.hub_diameter, (bore, *holes))
    if (
        not math.isclose(t * 3, 2 * c.track)
        or c.window_radius - c.window / 2 <= c.hub_diameter / 2
    ):
        raise SpecError("split drum stack or window clearance")
    from robot.arm.capstan import lift_track

    lane = lift_track(c) if side > 0 else c.track
    outer_hub = hub
    stack = [(fixed, -lane), (adjustable, lane), (hub, -t / 2), (hub, t / 2)]
    if side > 0:
        shim = _module_sheet(
            arm, "lift_shim", c.lift_shim, c.hub_diameter, (bore, *holes)
        )
        outer_hub = _module_sheet(
            arm, "lift_outer", c.lift_outer, c.hub_diameter, (bore, *holes)
        )
        stack.extend((shim, sign * (t + shim.thickness / 2)) for sign in (-1, 1))
    shoulder = lane + t / 2 + outer_hub.thickness
    stack.extend(
        (outer_hub, sign * (shoulder - outer_hub.thickness / 2)) for sign in (1, -1)
    )
    for i, (part, y) in enumerate(stack):
        yield _sheet(
            f"{part.name}_{i}",
            Placed(part, "XZ", side * (plane + y) - part.thickness / 2),
            part.density,
        )
    # Fill the journal through each bearing. Keep the spacer seated
    # against the actual laminate, including the thinner lift outer hub.
    depth = (c.bearing_pitch + layout(arm).t) / 2
    count = math.ceil((depth - shoulder) / t)
    end = shoulder + count * t
    if count < 1 or (side > 0 and plane + end >= layout(arm).lift_face):
        raise SpecError("drum journal stack exceeds carrier clearance")
    for sign in (-1, 1):
        for i in range(count):
            yield _sheet(
                f"journal_pack{sign}_{i}",
                Placed(
                    hub,
                    "XZ",
                    side * (plane + sign * (shoulder + (i + 0.5) * t)) - t / 2,
                ),
                hub.density,
            )
    face = (
        layout(arm).shoulder.head_face
        if side > 0
        else layout(arm).fork_inner + layout(arm).t
    )
    gap = plane - end - face
    direct = side < 0 and arm.split.enabled
    if direct:
        # Continue the inner bearing journal all the way to the fork face.
        layers = arm.split.journal_layers - count - 1
        if layers < 0 or not math.isclose(layers * t, gap, abs_tol=1e-10):
            raise SpecError("elbow journal cannot seat directly against fork")
        for i in range(layers):
            yield _sheet(
                f"fork_land{i}", Placed(hub, "XZ", -face - (i + 1) * t), hub.density
            )
    for i, hole in enumerate(() if direct else holes):
        yield Solid(
            f"drive_spacer{i}",
            "tube",
            (stock.spacers["m3"].outer / 2, hole.diameter / 2, gap),
            (hole.at[0], side * (face + gap / 2), hole.at[1]),
            "y",
            "aluminium",
            _density(arm, "aluminium"),
        )
    for i, track in enumerate((-lane, lane)):
        for j, sign in enumerate((-1, 1)):
            y = side * (plane + track + sign * (t + c.cheek) / 2)
            yield Solid(
                f"drum_guide{i}_{j}",
                "tube",
                (c.drum + c.guide_lip, c.window_radius + c.window / 2, c.cheek),
                (0, y, 0),
                "y",
                "petg",
                _density(arm, "petg"),
                printed=True,
            )
        cell = stock.capstan
        at = (0, side * (plane + track), -c.window_radius)
        if side > 0:
            x, z = radial(c.window_radius, c.lift_index)
            at = (x, at[1], z)
        elif arm.split.enabled:
            from robot.arm.split.drive import rotate

            x, z = rotate((0, -c.window_radius), outlets(arm)[i] + 90)
            at = (x, at[1], z)
        yield with_mass(
            Solid(f"termination{i}", "box", cell.cell, at, "x", "steel", 0),
            cell.cell_mass,
        )
    yield with_mass(
        Solid(
            "tensioner",
            "box",
            cell.n20,
            (
                0,
                side * plane,
                -c.window_radius if side > 0 or arm.split.enabled else c.window_radius,
            ),
            "x",
            "motor",
            0,
        ),
        cell.n20_mass,
    )
    yield Solid(
        "tension_screw",
        "cylinder",
        (stock.bolts["m4"].diameter / 2, c.stroke * 2, 0),
        (
            0,
            side * plane,
            -c.screw_radius if side > 0 or arm.split.enabled else c.screw_radius,
        ),
        "x",
        "steel",
        _density(arm, "steel"),
    )


def capstan_items(arm: Arm):
    from robot.arm.capstan import routes

    c = arm.capstan
    yield Item(
        "Stock predrilled right angle with M3 hardware", 4, "turret sides to deck HOLD"
    )
    if arm.frame.pan_rise:
        od, bore = arm.frame.pan_tube
        length = arm.frame.pan_rise - layout(arm).t
        yield Item(
            f"Aluminium pedestal tube Ø{od * 1000:g} × Ø{bore * 1000:g} × {length * 1000:g} mm",
            1,
            "Clamp between ground and pan flange HOLD",
        )
        yield Item(
            f"M6 countersunk tie, trim to {pan_tie_length(arm) * 1000:g} mm overall",
            arm.frame.pan_ties,
            "pan pedestal HOLD",
        )
        pattern = cat.load().motors["gim8108"].housing_holes
        assert pattern
        yield Item(
            "M3 pan housing screw, verify rear pattern and depth",
            pattern.count,
            "pan flange HOLD",
        )
    for route in routes(arm):
        where = route.name + " capstan HOLD"
        yield Item(
            f"2 mm SK78 12 strand, {math.ceil(route.cut * 1000)} mm incl tails",
            1,
            where,
        )
        yield Item(
            "Printed RH helical pinion, fit only"
            if arm.split.enabled
            else "6061 removable RH helical pinion, see profile",
            1,
            where,
        )
        yield Item("N20 gearmotor, verify continuous screw torque", 1, where)
        yield Item(
            f"M4 × {1000 * c.lead:g} screw, thrust bearing, lock and trunnions",
            1,
            where,
        )
        yield Item("1 kN inline tension cell and spliced-eye pin", 2, where)
        yield Item("MT6701 joint encoder and diametric magnet", 1, where)
        yield Item("6708 bearing, pinion and drum pairs", 4, where)
        if arm.split.enabled and route.name == "elbow":
            yield Item(
                "Ultra-low head M3 through bolts and nuts HOLD", 12, "both fork drums"
            )
        else:
            yield Item("Stock M3 output spacer and shoulder shim stack", 6, where)
        yield Item("M3 drum support through tie and spacer", 3, where)
        yield Item("Parallel shaft tensioner spur pair and screw lock", 1, where)
        if route.name == "lift":
            pattern = cat.load().motors["gim8108"].housing_holes
            assert pattern
            yield bolt_item("m3", lift_fastener(arm)[0], pattern.count // 2, where)
            yield Item(
                f"M3 × {c.lift_washer * 1000:g} mm thick washer with inter-plate and cheek spacers",
                pattern.count // 2,
                where,
            )
        else:
            yield Item("M3 support tie and stock spacer stack", 3, where)
        yield Item("M3 through pinion and adapter to motor", 6, where)
        if not arm.split.enabled or route.name == "lift":
            yield Item("M3 drum lock bolts and nuts", 6, where)


def lift_support_holes(arm: Arm):
    """Three fixed posts around the lift journal, outside the boss bore."""
    stock = cat.load()
    pattern = stock.motors["gim8108"].housing_holes
    assert pattern
    return circle_holes(
        3, pattern.circle, stock.bolts["m3"].clearance, start=math.pi / 2
    )


def support_holes(arm: Arm):
    return tuple(
        Hole(
            (-arm.capstan.brace_span - i * arm.arm.clamp / 3, 0),
            cat.load().bolts["m3"].clearance,
        )
        for i in range(3)
    )


def capstan_support(arm: Arm, lift: bool):
    """Output bearing carriers. Split ties both plates directly to the fixed ears."""
    c = arm.capstan
    stock = cat.load()
    L = layout(arm)
    sheet = stock.sheets[arm.arm.sheet]
    b = stock.bearings["6708"]
    gim = stock.motors["gim8108"]
    m = stock.bolts["m3"]
    pivot = arm.links["turret"].end if lift else arm.links["upper_arm"].end
    d = 1 if lift else -1
    x, _, z = pivot
    seat = Hole((0, 0), b.outer, "plain", "HOLD laser kerf and retention coupon")
    ties = lift_support_holes(arm) if lift else support_holes(arm)
    holes = (seat, *ties)
    plane = c.plane if lift else elbow_plane(arm)
    first = plane - c.bearing_pitch / 2
    last = plane + c.bearing_pitch / 2
    # Stand-offs run between the strands, never through a rotating rim.
    sets = [("drum_cap", last, holes)]
    ranges = [(last + sheet.thickness / 2, L.lift_face + gim.boss[1] - L.tb)]
    if not lift:
        sets.append(("drum_rail", first, holes))
        ranges = [
            (L.outer + L.t, first - sheet.thickness / 2),
            (first + sheet.thickness / 2, last - sheet.thickness / 2),
        ]
        if not arm.split.enabled:
            clamp = Sheet(
                "outrigger_clamp",
                arm.arm.sheet,
                L.t,
                _density(arm, sheet.material),
                *wrap(ties, arm.arm.edge),
                holes=ties,
            )
            for sign in (-1, 1):
                yield _sheet(
                    f"clamp_rail{sign}",
                    Placed(clamp, "XZ", sign * (L.outer + L.t / 2) - L.t / 2, (x, z)),
                    clamp.density,
                )
        for i, h in enumerate(ties):
            yield _sleeve(arm, f"rail{i}_support", x + h.at[0], 0, arm.arm.clamp_sleeve)
    diameter = stock.spacers["m3"].outer
    if arm.split.enabled and not lift:
        diameter = arm.split.rail_diameter
        if (
            not m.clearance < diameter <= 2 * arm.arm.edge
            or any(y <= x for x, y in ranges)
            or c.brace_span <= c.drum + c.guide_lip + diameter / 2
        ):
            raise SpecError("invalid elbow support stack")
    for i, h in enumerate(ties):
        if arm.split.enabled and not lift:
            # Stock all-thread between outside nuts. Keep the through path
            # continuous across both carrier plates, both ears and the sleeve.
            outboard = -last - sheet.thickness / 2
            inboard = L.outer + L.t
            from robot.arm.split.shoulder import through_tie

            yield from through_tie(
                arm, f"rail_tie{i}_", x + h.at[0], z + h.at[1], outboard, inboard, m
            )
        for j, (start, stop) in enumerate(ranges):
            if stop > start:
                yield Solid(
                    f"rail_spacer{i}_{j}",
                    "tube",
                    (diameter / 2, m.clearance / 2, stop - start),
                    (x + h.at[0], d * (start + stop) / 2, z + h.at[1]),
                    "y",
                    "aluminium",
                    _density(arm, "aluminium"),
                )
    for name, y, holes in sets:
        panel = Sheet(
            "lift_drum_support" if lift else "drum_support",
            arm.arm.sheet,
            sheet.thickness,
            _density(arm, sheet.material),
            *wrap(holes, arm.arm.edge),
            holes=holes,
        )
        yield _sheet(
            name,
            Placed(panel, "XZ", d * y - sheet.thickness / 2, (x, z)),
            panel.density,
        )
        yield with_mass(
            Solid(
                name + "_bearing",
                "tube",
                (b.outer / 2, b.bore / 2, b.width),
                (x, d * y, z),
                "y",
                "steel",
                0,
            ),
            b.mass,
        )


def capstan_runs(arm, route):
    """Nominal side profiles of the two straight runs on their carrier."""
    from robot.arm.capstan import strand

    c = arm.capstan
    for sign in (1, -1):
        (x, y, z), (u, v, w) = strand(arm, route, sign)
        dx, dz = (
            (z - w) * c.cord / (2 * route.tangent),
            (u - x) * c.cord / (2 * route.tangent),
        )
        outline = (
            (x - dx, z - dz),
            (u - dx, w - dz),
            (u + dx, w + dz),
            (x + dx, z + dz),
        )
        # Include the wraps as a distributed mass allowance.
        mass = (route.cut - 2 * c.allowance) * cat.load().capstan.line_mass / 2
        density = mass / (route.tangent * c.cord**2)
        profile = Sheet("strand", "", c.cord, density, outline)
        place = Placed(profile, "XZ", (y + v - c.cord) / 2)
        yield replace(
            _sheet(f"{route.name}_strand{sign}", place, density), material="tendon"
        )
