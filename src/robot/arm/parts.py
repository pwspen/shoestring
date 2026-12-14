"""The spec as solids and hinges: each link's tube and hubs (hubs.py), its
motors and lumps, and the joints between them. This is what the CAD script and
the simulator both compile from, so their masses agree exactly.

A rod drive becomes two more bodies (crank and rod) and three hinges, the last
closing a loop; a tree-only solver gets them lumped onto the links instead.
"""

from dataclasses import replace
from fractions import Fraction

from robot.arm import hubs
from robot.arm.solid import AXES, WORLD, Hinge, Item, Solid, add, lump
from robot.arm.spec import Arm, Joint, Link, Part, SpecError, Vec

__all__ = ["AXES", "WORLD", "Hinge", "Item", "Solid", "assembly", "solids"]


def _lump(
    name: str, shape: str, size: Vec, at: Vec, axis: str, arm: Arm, part: Part
) -> Solid:
    material = part.material or "motor"
    density = arm.materials[material].density
    if part.mass is not None:
        probe = Solid(name, shape, size, at, axis, material, 1.0)
        density = part.mass / probe.volume
    return Solid(name, shape, size, at, axis, material, density)


def solids(arm: Arm, link: Link) -> list[Solid]:
    """A link's bodies: its tube between the hubs, the hubs, motors and lumps."""
    g, tube = arm.arm, arm.tube
    name = next(k for k, v in arm.links.items() if v is link)
    out: list[Solid] = []
    if link.tube:
        start, end = link.hubs
        x0 = start.x + (g.socket if start.kind == "socket" else g.bracket)
        x1 = end.x - g.bracket
        if abs(x1 - x0 - tube.length) > 1e-6:
            raise SpecError(
                f"{name}: hubs {x0 * 1000:.1f}..{x1 * 1000:.1f} mm apart leave "
                f"{(x1 - x0) * 1000:.1f} mm for a {tube.length * 1000:.1f} mm tube"
            )
        radius = tube.outer / 2
        size = (radius, radius - tube.wall, tube.length)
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
            )
        )
    for hub in link.hubs:
        built = hubs.build(arm, name, hub)
        prefix = hub.kind + "_"
        out += [replace(s, name=prefix + s.name) for s in built.solids]
    for i, part in enumerate(link.parts):
        if part.motor:
            out += hubs.motor_solids(arm, part.motor, part, f"{part.motor}{i}")
        elif part.box:
            out.append(
                _lump(f"part{i}", "box", part.box, part.at, part.axis, arm, part)
            )
    return out


def items(arm: Arm) -> list[Item]:
    """Every bought part the arm needs, one line per part and place."""
    out: list[Item] = []
    for name, link in arm.links.items():
        for hub in link.hubs:
            out += hubs.build(arm, name, hub).items
            if hub.kind == "shoulder":
                out += hubs.shoulder_motors(arm).items
    for joint in arm.joints:
        if (d := joint.drive) is not None:
            out += hubs.crank(arm).items
            out.append(Item("rod_end phs6", 2 * d.rods, f"{joint.name} rods"))
            span = arm.link_of(arm.joints[arm.index[joint.name] - 1]).length
            outer, inner = d.rod
            od_inches = Fraction(outer / 0.0254).limit_denominator()
            wall_inches = (outer - inner) / (2 * 0.0254)
            out.append(
                Item(
                    f"rod {od_inches} in OD × {wall_inches:.3f} in wall "
                    f"{d.rod_grade or d.material} tube, {_rod_length(arm, span) * 1000:.0f} mm, "
                    "drill both ends to 5 mm then tap M6 × 1",
                    d.rods,
                    f"{joint.name} rods",
                )
            )
    return out


def _rod_length(arm: Arm, span: float) -> float:
    """The rod tube between its rod ends' ball centres, 15 mm each threaded in."""
    from robot.arm import catalog

    end = catalog.load().rod_ends["phs6"].centre_to_end
    return span - 2 * end + 0.03


def drive_solids(
    arm: Arm, joint: Joint, span: float
) -> tuple[list[Solid], list[Solid]]:
    """A rod drive's crank (frame on the shoulder axis in the -y rod's plane,
    x along the forearm) and one rod (frame at the crank pin, x along the
    upper arm, `span` pin to pin). The lugs are the fork ears' tails."""
    d = joint.drive
    assert d
    crank = hubs.crank(arm).solids
    end = Part((0.0, 0.0, 0.0), mass=d.rod_end, material=d.material)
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
        _lump("end0", "box", (0.03, 0.012, 0.012), (0.0, 0.0, 0.0), "x", arm, end),
        _lump("end1", "box", (0.03, 0.012, 0.012), (span, 0.0, 0.0), "x", arm, end),
    ]
    return crank, rod


def assembly(
    arm: Arm, closed: bool = False
) -> tuple[dict[str, list[Solid]], list[Hinge]]:
    """Every body's solids and the hinges between them, tree order.

    `closed`: rod drives are real bodies and a loop-closing hinge; otherwise
    the crank is lumped onto its base link and half the rod onto each pin.
    """
    bodies = {j.link: list(solids(arm, arm.link_of(j))) for j in arm.joints}
    hinges: list[Hinge] = []
    parent, at = WORLD, (0.0, 0.0, 0.0)
    for j in arm.joints:
        driven = not (closed and j.drive)
        hinges.append(
            Hinge(j.name, parent, j.link, j.axis, at, range=j.range, driven=driven)
        )
        if any(h.kind == "shoulder" for h in arm.link_of(j).hubs):
            bodies[parent] += hubs.shoulder_motors(arm).solids
        parent, at = j.link, arm.link_of(j).end
    rod_y = hubs.layout(arm).rod_y
    for i, j in enumerate(arm.joints):
        if not j.drive:
            continue
        d, base, mid = j.drive, arm.joints[i - 2], arm.joints[i - 1]
        span = arm.link_of(mid).length
        crank, rod = drive_solids(arm, j, span)
        crank_at = add(arm.link_of(base).end, (0.0, rod_y, 0.0))
        # Rod planes in the crank frame: the -y one is its own, a second mirrors it.
        planes = [0.0, -2 * rod_y][: d.rods]
        if closed:
            crank_body = f"{j.name}_crank"
            bodies[crank_body] = crank
            hinges.append(
                Hinge(
                    crank_body, base.link, crank_body, mid.axis, crank_at, driven=True
                )
            )
            # Tree hinges first, then the loop closers: Newton wants the
            # articulation's joints contiguous.
            lugs = []
            for n, plane in enumerate(planes):
                tag = "" if n == 0 else str(n + 1)
                rod_body = f"{j.name}_rod{tag}"
                bodies[rod_body] = rod
                hinges.append(
                    Hinge(
                        f"{j.name}_pin{tag}",
                        crank_body,
                        rod_body,
                        mid.axis,
                        (-d.crank, plane, 0.0),
                    )
                )
                lugs.append(
                    Hinge(
                        f"{j.name}_lug{tag}",
                        rod_body,
                        j.link,
                        mid.axis,
                        (span, 0.0, 0.0),
                        (-d.crank, rod_y + plane, 0.0),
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
            for n, plane in enumerate(planes):
                tag = "" if n == 0 else str(n + 1)
                at = add(crank_at, (-d.crank, plane, 0.0))
                bodies[base.link].append(lump(f"rod_half{tag}", half, at, d.material))
                bodies[j.link].append(
                    lump(
                        f"rod_half{tag}",
                        half,
                        (-d.crank, rod_y + plane, 0.0),
                        d.material,
                    )
                )
    return bodies, hinges


def sheets(arm: Arm) -> dict[str, tuple[int, "hubs.Sheet"]]:
    """Every sheet part the assembly uses, by name, with how many."""
    bodies, _ = assembly(arm, closed=True)
    out: dict[str, tuple[int, hubs.Sheet]] = {}
    for solids_ in bodies.values():
        for s in solids_:
            if s.sheet:
                qty, _ = out.get(s.sheet.sheet.name, (0, s.sheet.sheet))
                out[s.sheet.sheet.name] = (qty + 1, s.sheet.sheet)
    return out


def mass_properties(parts: list[Solid]) -> tuple[float, Vec, list[list[float]]]:
    """Total mass, centre of mass and inertia tensor about it, body axes."""
    mass = sum(s.mass for s in parts)
    com = tuple(sum(s.mass * s.at[k] for s in parts) / mass for k in range(3))
    tensor = [[0.0] * 3 for _ in range(3)]
    for s in parts:
        d = [s.at[k] - com[k] for k in range(3)]
        dd = sum(x * x for x in d)
        for i in range(3):
            for j in range(3):
                tensor[i][j] += s.mass * ((dd if i == j else 0.0) - d[i] * d[j])
            tensor[i][i] += s.inertia[i]
    return mass, com, tensor  # type: ignore[return-value]


def balance(arm: Arm, g: float = 9.81) -> tuple[float, float]:
    """Peak torque k·a·b of the shoulder and elbow gravity springs, N·m.

    The shoulder spring carries the upper arm plus everything beyond the elbow
    as a point mass there; the elbow spring, on the crank the rod keeps parallel
    to the forearm, carries the forearm chain about the elbow (exact at straight
    wrist pitch).
    """
    bodies, _ = assembly(arm)
    links = [arm.link_of(joint) for joint in arm.joints[1:]]
    props = [mass_properties(bodies[joint.link]) for joint in arm.joints[1:]]
    (m1, com1, _), upper = props[0], links[0]
    distal = sum(m for m, _, _ in props[1:])
    shoulder = g * (m1 * com1[0] + distal * upper.length)
    elbow, along = 0.0, 0.0
    for link, (m, com, _) in zip(links[1:], props[1:]):
        elbow += g * m * (along + com[0])
        along += link.length
    return shoulder, elbow
