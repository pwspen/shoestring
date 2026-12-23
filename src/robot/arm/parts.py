"""The spec as solids and hinges: each link's tube and hubs (hubs.py), its
motors and lumps, and the joints between them. This is what the CAD script and
the simulator both compile from, including the rolling bank at mid stroke.

In the archived linkage study a rod drive becomes two more bodies (crank and rod) and three hinges, the last
closing a loop; a tree-only solver gets them lumped onto the links instead.
"""

import math
from collections import defaultdict
from collections.abc import Sequence
from dataclasses import replace
from fractions import Fraction

from robot.arm import catalog, claw, hubs
from robot.arm.solid import (
    AXES,
    WORLD,
    BankPart,
    Fastener,
    Hinge,
    Item,
    Solid,
    add,
    lump,
    primitives,
    with_mass,
)
from robot.arm.spec import Arm, Joint, Link, Part, SpecError, Vec

__all__ = [
    "AXES",
    "WORLD",
    "BankPart",
    "Hinge",
    "Item",
    "Solid",
    "assembly",
    "primitives",
    "solids",
]


def _lump(
    name: str, shape: str, size: Vec, at: Vec, axis: str, arm: Arm, part: Part
) -> Solid:
    material = part.material or "motor"
    density = arm.materials[material].density
    if part.mass is not None:
        probe = Solid(name, shape, size, at, axis, material, 1.0)
        density = part.mass / probe.volume
    return Solid(name, shape, size, at, axis, material, density)


def solids(arm: Arm, link: Link, *, mounted: bool = False) -> list[Solid | BankPart]:
    """A link's bodies: its tube between the hubs, the hubs, motors and lumps."""
    g, tube = arm.arm, arm.tube
    name = next(k for k, v in arm.links.items() if v is link)
    if name == "hand":
        return claw.hand(arm)
    if name == "jaw":
        return [claw.finger(arm)]
    out: list[Solid | BankPart] = []
    if link.tube and not (arm.split.enabled and name == "forearm"):
        start, end = link.hubs
        reach = {"socket": g.socket}
        if start.kind == "shoulder":
            layout = hubs.layout(arm)
            reach["shoulder"] = layout.shoulder.start
            reach["elbow"] = layout.elbow_clamp.start
        x0 = start.x + reach.get(start.kind, g.bracket)
        x1 = end.x - reach.get(end.kind, g.bracket)
        length = link.cut or tube.length
        if name == "forearm" and arm.hollow:
            setback = arm.bank.setback
            length += g.socket + setback
            x0 -= g.socket + setback
        if abs(x1 - x0 - length) > 1e-6:
            raise SpecError(
                f"{name}: hubs {x0 * 1000:.1f}..{x1 * 1000:.1f} mm apart leave "
                f"{(x1 - x0) * 1000:.1f} mm for a {length * 1000:.1f} mm tube"
            )
        radius = tube.outer / 2
        size = (radius, radius - tube.wall, length)
        density = arm.materials[tube.material].density
        out.append(
            Solid(
                "tube",
                "tube",
                size,
                ((x0 + x1) / 2, 0.0, 0.0),
                "x",
                tube.material,
                density,
                opacity=link.opacity,
            )
        )
    for hub in link.hubs:
        built = hubs.build(arm, name, hub, mounted=mounted)
        if built.cross_holes:
            out[0] = replace(out[0], cross_holes=out[0].cross_holes + built.cross_holes)
        prefix = hub.kind + "_"
        out += [replace(s, name=prefix + s.name) for s in built.solids]
    for i, part in enumerate(link.parts):
        if part.motor:
            if mounted and name == "turret":
                part = replace(part, at=add(part.at, (0, 0, -hubs.layout(arm).t)))
            out += hubs.motor_solids(arm, part.motor, part, f"{part.motor}{i}")
        elif part.box:
            out.append(
                _lump(f"part{i}", "box", part.box, part.at, part.axis, arm, part)
            )
    if not arm.linkage_reference:
        if name == "upper_arm":
            out.extend(hubs.capstan_drum(arm, 1))
            out.extend(hubs.capstan_support(arm, False))
            bores = tuple(
                (link.length + h.at[0], 0, h.diameter / 2)
                for h in hubs.support_holes(arm)
            )
            out[0] = replace(out[0], cross_holes=out[0].cross_holes + bores)
        elif name == "elbow_hub":
            out.extend(hubs.capstan_drum(arm, -1))
    if arm.split.enabled:
        from robot.arm.split import elbow, takeoff, tension

        out = elbow.install(arm, name, out)
        out.extend(takeoff.solids(arm, name))
        out.extend(tension.solids(arm, name))
    elif name == "forearm" and arm.bank.enabled:
        out.extend(arm.bank_model.components)
    return out


def spacer_cuts(arm: Arm) -> dict[float, list[str]]:
    """Each rod-end stack occurs on both sides of the arm."""
    cuts = defaultdict(list)
    d = arm.drive
    for end, stacks, outside in (
        ("crank", d.crank_stacks, "head"),
        ("fork", d.fork_stacks, "outer"),
    ):
        for pin, stack in zip("AB", stacks, strict=True):
            for side, length in zip(("plate", outside), stack, strict=True):
                if width := hubs.spacer_length(length):
                    cuts[width].extend([f"{end} {pin} {side}"] * 2)
    return dict(sorted(cuts.items()))


def spacer_stock(arm: Arm) -> Fastener:
    tube = catalog.load().spacers["m6"]
    cuts = spacer_cuts(arm)
    total = sum(w * len(places) for w, places in cuts.items())
    qty = sum(map(len, cuts.values()))
    rough = total + qty * arm.arm.cut_allowance
    return Fastener(
        f"Ø{tube.outer * 1000:g} OD × Ø{tube.bore * 1000:g} ID {tube.material} tube",
        1,
        f"{qty} rod-end spacers, {total * 1000:g} mm finished, allow {rough * 1000:g} mm plus kerf and end trim",
    )


def items(arm: Arm) -> list[Item]:
    """Every bought part the arm needs, one line per part and place."""
    out: list[Item] = []
    for name, link in arm.links.items():
        for hub in link.hubs:
            out += hubs.build(arm, name, hub, mounted=True).items
            if hub.kind == "shoulder":
                out += hubs.shoulder_motors(arm).items
    if not arm.linkage_reference:
        return out + list(hubs.capstan_items(arm)) + hubs.balance_items(arm)
    for joint in arm.joints:
        if (d := joint.drive) is not None:
            out += hubs.crank(arm).items
            out.append(spacer_stock(arm))
            count = 2 * len(d.pins)
            for hand in ("RH", "LH"):
                out.append(
                    Fastener(f"POS6 male steel M6 × 1 {hand}", count, joint.name)
                )
                out.append(Fastener(f"M6 × 1 thin jam nut {hand}", count, joint.name))
            span = arm.link_of(arm.joints[arm.index[joint.name] - 1]).length
            outer, inner = d.rod
            od_inches = Fraction(outer / 0.0254).limit_denominator()
            wall_inches = (outer - inner) / (2 * 0.0254)
            out.append(
                Item(
                    f"rod {od_inches} in OD × {wall_inches:.3f} in wall "
                    f"{d.rod_grade or d.material} tube, {_rod_length(arm, span) * 1000:.0f} mm, "
                    "drill both ends to 5 mm then tap M6 × 1 (one RH, one LH)",
                    count,
                    f"{joint.name} rods",
                )
            )
    return out + hubs.balance_items(arm)


def _rod_length(arm: Arm, span: float) -> float:
    """Nominal stock cut with equal thread engagement at both ends."""
    end = catalog.load().rod_ends["pos6"].centre_to_end
    return span - 2 * (end - arm.drive.engagement)


def drive_solids(
    arm: Arm, joint: Joint, span: float
) -> tuple[list[Solid], list[Solid]]:
    """The shoulder crank and one adjustable rod, local x from crank to lug."""
    d = joint.drive
    assert d
    crank = hubs.crank(arm).solids
    c = catalog.load()
    end = c.rod_ends["pos6"]
    length = _rod_length(arm, span)
    rod = [
        Solid(
            "rod",
            "tube",
            (d.rod[0] / 2, d.rod[1] / 2, length),
            (span / 2, 0.0, 0.0),
            "x",
            d.material,
            arm.materials[d.material].density,
        ),
    ]
    # Head and exposed stem share the end mass. Nuts are separate so
    # the clearance envelope includes the hex corners.
    steel = arm.materials["steel"].density
    nut = c.bolts[end.thread]
    stem_start = end.housing_outer / 2
    stem_end = end.centre_to_end - d.engagement - nut.thin_nut
    for i, (x, sign) in enumerate(((0.0, 1), (span, -1))):
        head = Solid(
            f"eye{i}",
            "tube",
            (end.housing_outer / 2, end.bore / 2, end.ball_width),
            (x, 0.0, 0.0),
            "y",
            "steel",
            steel,
        )
        stem = Solid(
            f"stem{i}",
            "cylinder",
            (nut.diameter / 2, stem_end - stem_start, 0.0),
            (x + sign * (stem_start + stem_end) / 2, 0.0, 0.0),
            "x",
            "steel",
            steel,
        )
        share = head.volume / (head.volume + stem.volume)
        jam = Solid(
            f"nut{i}",
            "tube",
            (nut.nut[0] / math.sqrt(3), nut.diameter / 2, nut.thin_nut),
            (x + sign * (stem_end + nut.thin_nut / 2), 0.0, 0.0),
            "x",
            "steel",
            steel,
        )
        rod.extend(
            (
                with_mass(head, share * end.mass),
                with_mass(stem, (1 - share) * end.mass),
                with_mass(jam, jam.mass * 0.8),
            )
        )
    return crank, rod


def torque_limits(arm: Arm, joint: Joint) -> tuple[float, float]:
    """Rated and brief output torque, gripper referred to single-jaw travel."""
    motor = arm.motors[joint.motor]
    ratio = joint.ratio * (2 if joint.name == "gripper" else 1)
    continuous, peak = motor.continuous * ratio, motor.peak * ratio
    if joint.name == "forearm_roll":
        stop = arm.arm.series_stiffness * ratio**2 * math.radians(arm.arm.roll_stop)
        peak = min(peak * arm.arm.roll_efficiency, stop)
        continuous *= arm.arm.roll_efficiency
        if arm.split.enabled:
            peak = min(peak, arm.split.roll_limit)
            continuous = min(continuous, peak)
    return continuous, peak


def rotor(arm: Arm, joint: Joint) -> float:
    """kg·m² of motor rotor the joint turns: through the ratio squared, or
    none behind a series spring, where the horn is posed rather than pushed."""
    if joint.series:
        return 0.0
    return arm.motors[joint.motor].rotor * joint.ratio**2


def assembly(
    arm: Arm, closed: bool = False, *, mounted: bool = False
) -> tuple[dict[str, list[Solid | BankPart]], list[Hinge]]:
    """Every body's solids and the hinges between them, tree order.

    `closed`: rod drives are real bodies and a loop-closing hinge; otherwise
    the crank is lumped onto its base link and half the rod onto each pin.
    CAD and simulation set mounted. Bare linkage checks can omit the frame.
    """
    bodies = {j.link: solids(arm, arm.link_of(j), mounted=mounted) for j in arm.joints}
    hinges: list[Hinge] = []
    parent, at = WORLD, (0.0, 0.0, 0.0)
    for j in arm.joints:
        driven = not (arm.linkage_reference and closed and j.drive)
        hinges.append(
            Hinge(
                j.name,
                parent,
                j.link,
                j.axis,
                at,
                range=j.range,
                driven=driven,
                armature=rotor(arm, j) if driven else 0.0,
            )
        )
        if any(h.kind == "shoulder" for h in arm.link_of(j).hubs):
            bodies[parent] += hubs.shoulder_motors(arm).solids
        parent, at = j.link, arm.link_of(j).end
    # The gripper command describes the included angle. The two siblings
    # turn by equal amounts about opposite axes, starting together.
    i = arm.index["gripper"]
    jaw = replace(
        hinges[i], at=arm.claw_hinge(1), range=(0, math.degrees(arm.jaw_open))
    )
    hinges[i] = jaw
    hinges.insert(
        i + 1,
        replace(
            jaw,
            name="opposite",
            child="opposite",
            follows=jaw.name,
            at=arm.claw_hinge(-1),
            axis=tuple(-x for x in jaw.axis),
        ),
    )
    bodies["opposite"] = [claw.opposite(bodies["jaw"][0])]
    layout = hubs.layout(arm)
    for i, j in enumerate(arm.joints):
        if not arm.linkage_reference or not j.drive:
            continue
        d, base, mid = j.drive, arm.joints[i - 2], arm.joints[i - 1]
        span = arm.link_of(mid).length
        crank, rod = drive_solids(arm, j, span)
        crank_at = arm.link_of(base).end
        pins = [
            (x, y, z)
            for (x, z), plane in zip(d.pins, (layout.rod_y, layout.outer_rod_y))
            for y in (plane, -plane)
        ]
        if closed:
            crank_body = f"{j.name}_crank"
            bodies[crank_body] = crank
            hinges.append(
                Hinge(
                    crank_body,
                    base.link,
                    crank_body,
                    mid.axis,
                    crank_at,
                    # Absolute forearm elevation is lift minus flexion.
                    range=(d.crank_min, mid.range[1] - j.range[0]),
                    driven=True,
                    armature=rotor(arm, j),
                )
            )
            # Tree hinges first, then the loop closers: Newton wants the
            # articulation's joints contiguous.
            lugs = []
            for n, pin in enumerate(pins):
                tag = "" if n == 0 else str(n + 1)
                rod_body = f"{j.name}_rod{tag}"
                # Ball centres can differ slightly along the pin axis.
                # Keep the stock tube parallel. Set the fork eye, nut and
                # stem at the true plane instead of burying them in a shim.
                y = math.copysign(layout.fork_planes[n // 2], pin[1])
                dy = y - pin[1]
                bodies[rod_body] = [
                    replace(s, at=add(s.at, (0.0, dy, 0.0)))
                    if s.name in ("eye1", "stem1", "nut1")
                    else s
                    for s in rod
                ]
                hinges.append(
                    Hinge(
                        f"{j.name}_pin{tag}",
                        crank_body,
                        rod_body,
                        mid.axis,
                        pin,
                    )
                )
                lugs.append(
                    Hinge(
                        f"{j.name}_lug{tag}",
                        rod_body,
                        j.link,
                        mid.axis,
                        (span, dy, 0.0),
                        (pin[0], y, pin[2]),
                        closes=True,
                    )
                )
            hinges += lugs
        else:
            half = sum(s.mass for s in rod) / 2
            bodies[base.link] += [
                replace(s, at=add(s.at, crank_at), name=f"crank_{s.name}")
                for s in crank
            ]
            for n, pin in enumerate(pins):
                tag = "" if n == 0 else str(n + 1)
                at = add(crank_at, pin)
                bodies[base.link].append(lump(f"rod_half{tag}", half, at, d.material))
                bodies[j.link].append(
                    lump(
                        f"rod_half{tag}",
                        half,
                        pin,
                        d.material,
                    )
                )
    if not arm.linkage_reference:
        from robot.arm import capstan

        for route, body in zip(
            capstan.routes(arm), ("turret", "upper_arm"), strict=True
        ):
            bodies[body].extend(hubs.capstan_runs(arm, route))
    if mounted:
        # Raise the U and everything it carries, leaving the pan motor on the base.
        mount = hubs.balance_mount(arm)
        hinges[0] = replace(
            hinges[0], at=(0, 0, arm.frame.pan_rise + mount.plate.thickness)
        )
        bodies["turret"].extend(hubs.balance_solids(arm, mount))
    if arm.split.enabled:
        from robot.arm.split import bank

        bodies["bank"] = list(bank.components(arm))
        travel = arm.split.bank_travel
        hinges.append(
            Hinge(
                "bank_roll",
                "elbow_hub",
                "bank",
                (1, 0, 0),
                (0, 0, arm.split.height),
                range=(-travel, travel),
            )
        )
    return bodies, hinges


def sheets(arm: Arm) -> dict[str, tuple[int, "hubs.Sheet"]]:
    """Every sheet part the assembly uses, by name, with how many."""
    bodies, _ = assembly(arm, closed=True, mounted=True)
    bodies[WORLD] = hubs.stationary(arm)
    if not arm.split.enabled:
        bodies["turret"].extend(hubs.datum_hardware(arm))
    out: dict[str, tuple[int, hubs.Sheet]] = {}
    for solids_ in bodies.values():
        for s in solids_:
            if s.sheet and s.sheet.sheet.stock:
                qty, _ = out.get(s.sheet.sheet.name, (0, s.sheet.sheet))
                out[s.sheet.sheet.name] = (qty + 1, s.sheet.sheet)
    return out


def mass_properties(
    parts: Sequence[Solid | BankPart],
) -> tuple[float, Vec, list[list[float]]]:
    """Total mass, centre of mass and inertia tensor about it, body axes."""
    mass = sum(s.mass for s in parts)
    # Keep the visual boxes centred on their bounds, but use the cut
    # profiles for gravity. Individual sheet inertias remain box estimates.
    centres = [
        s.sheet.to_link(s.sheet.sheet.centroid) if s.sheet else s.at for s in parts
    ]
    com = tuple(
        sum(s.mass * at[k] for s, at in zip(parts, centres)) / mass for k in range(3)
    )
    tensor = [[0.0] * 3 for _ in range(3)]
    for s, at in zip(parts, centres):
        d = [at[k] - com[k] for k in range(3)]
        dd = sum(x * x for x in d)
        local = s.tensor
        for i in range(3):
            for j in range(3):
                tensor[i][j] += s.mass * ((dd if i == j else 0.0) - d[i] * d[j])
                tensor[i][j] += local[i][j]
    return mass, com, tensor  # type: ignore[return-value]


def gravity_moments(
    arm: Arm, g: float = 9.81, *, closed: bool = True, mounted: bool = False
) -> tuple[float, float, float]:
    """Lift amplitude and forearm x,z first moments in N·m at neutral wrist.

    Each rod translates with its crank pin and spans along the upper arm.
    The open tree puts half on the fixed turret, so compensate that model
    using just the moving half. The real crank rotates with the forearm.
    """
    bodies, hinges = assembly(arm, closed=True, mounted=mounted)
    return assembly_moments(arm, bodies, hinges, closed, g)


def assembly_moments(arm, bodies, hinges, closed, g=9.81):
    """Neutral gravity moments from the full assembly, including the rods."""
    props = {k: mass_properties(v)[:2] for k, v in bodies.items()}
    upper = arm.links["upper_arm"]
    m1, com1 = props["upper_arm"]
    rods = sum(m for k, (m, _) in props.items() if k.startswith("elbow_flex_rod"))
    # Walk from the elbow to include every digit.
    origins = {"elbow_hub": (0.0, 0.0, 0.0)}
    for hinge in hinges:
        if hinge.parent in origins and not hinge.closes:
            origins[hinge.child] = add(origins[hinge.parent], hinge.at)
    distal = sum(props[name][0] for name in origins)
    shoulder = g * (m1 * com1[0] + (distal + rods / 2) * upper.length)
    x = z = 0.0
    for name, origin in origins.items():
        m, com = props[name]
        x += m * (origin[0] + com[0])
        z += m * (origin[2] + com[2])
    if closed and arm.linkage_reference:
        mass, com = props["elbow_flex_crank"]
        x += mass * com[0]
        z += mass * com[2]
    weight = rods / len(arm.drive.pins) * (1 if closed else 0.5)
    for px, pz in arm.drive.pins:
        x += weight * px
        z += weight * pz
    return shoulder, g * x, g * z


def balance(arm: Arm, g: float = 9.81) -> tuple[float, float]:
    """Peak lift and crank torque for independent vertical balance posts."""
    shoulder, x, z = gravity_moments(arm, g)
    return shoulder, math.hypot(x, z)
