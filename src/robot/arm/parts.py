"""The spec as solids and hinges: each link's tube, sandwich brackets, motors
and lumps as axis-aligned boxes, cylinders and tubes with a density, and the
joints between them. This is what the CAD script and the simulator both
compile from, so their masses agree exactly.

A rod drive becomes two more bodies (crank and rod) and three hinges, the last
closing a loop; a tree-only solver gets them lumped onto the links instead.
"""

import math
from dataclasses import dataclass, replace

from robot.arm.spec import Arm, Joint, Link, Part, Vec

AXES = {"x": 0, "y": 1, "z": 2}
WORLD = "base"  # the grounded parent of the first hinge


@dataclass(frozen=True)
class Solid:
    name: str
    shape: str  # box | cylinder | tube
    size: (
        Vec  # box: x, y, z; cylinder: (radius, length, 0); tube: (outer, inner, length)
    )
    at: Vec  # centre in the body frame
    axis: str  # a cylinder's or tube's
    material: str
    density: float

    @property
    def volume(self) -> float:
        if self.shape == "box":
            return math.prod(self.size)
        outer, inner, length = self._round
        return math.pi * (outer**2 - inner**2) * length

    @property
    def mass(self) -> float:
        return self.density * self.volume

    @property
    def _round(self) -> Vec:
        return self.size if self.shape == "tube" else (self.size[0], 0.0, self.size[1])

    @property
    def inertia(self) -> Vec:
        """Principal moments about the centre, in the body axes."""
        m = self.mass
        if self.shape == "box":
            x, y, z = self.size
            return (
                m * (y * y + z * z) / 12,
                m * (x * x + z * z) / 12,
                m * (x * x + y * y) / 12,
            )
        outer, inner, length = self._round
        along = m * (outer**2 + inner**2) / 2
        across = along / 2 + m * length**2 / 12
        return tuple(along if a == AXES[self.axis] else across for a in range(3))  # type: ignore[return-value]


@dataclass(frozen=True)
class Hinge:
    """A revolute joint between two bodies, at `at` in the parent's frame."""

    name: str
    parent: str
    child: str
    axis: Vec
    at: Vec
    child_at: Vec = (0.0, 0.0, 0.0)  # the same point in the child's frame
    range: tuple[float, float] | None = None  # degrees
    driven: bool = False  # an actuator's torque acts here
    closes: bool = False  # closes a kinematic loop, so not part of the tree


def _add(a: Vec, b: Vec) -> Vec:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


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
    g, tube = arm.arm, arm.tube
    out: list[Solid] = []
    if link.tube:
        radius = tube.outer / 2
        size = (radius, radius - tube.wall, tube.length)
        at = (g.bracket + tube.length / 2, 0.0, 0.0)
        density = arm.materials[tube.material].density
        out.append(Solid("tube", "tube", size, at, "x", tube.material, density))
    for i, x in enumerate(link.brackets):
        # A PETG core wrapped round the tube end, two aluminium ears alongside
        # reaching from the pivot to the end of the clamp.
        inward = 1 if x < link.length / 2 else -1
        core_x = x + inward * (g.bracket + g.clamp / 2)
        ear_len = g.bracket + g.clamp + 0.02
        ear_x = x + inward * (ear_len / 2 - 0.02)
        petg, alu = arm.materials["petg"].density, arm.materials["aluminium"].density
        radius = tube.outer / 2
        size = (radius + 0.004, radius, g.clamp)
        out.append(
            Solid(f"core{i}", "tube", size, (core_x, 0.0, 0.0), "x", "petg", petg)
        )
        for side in (1, -1):
            at = (ear_x, side * (radius + 0.004 + g.bar[1] / 2), 0.0)
            name = f"ear{i}{'+' if side > 0 else '-'}"
            out.append(
                Solid(
                    name,
                    "box",
                    (ear_len, g.bar[1], g.bar[0]),
                    at,
                    "x",
                    "aluminium",
                    alu,
                )
            )
    for i, part in enumerate(link.parts):
        if part.motor:
            motor = arm.motors[part.motor]
            if len(motor.size) == 2:
                shape, size = "cylinder", (motor.size[0] / 2, motor.size[1], 0.0)
            else:
                shape, size = "box", (motor.size[0], motor.size[1], motor.size[2])
            lump = Part(part.at, mass=motor.mass, axis=part.axis)
            out.append(
                _lump(f"{part.motor}{i}", shape, size, part.at, part.axis, arm, lump)
            )
        elif part.box:
            out.append(
                _lump(f"part{i}", "box", part.box, part.at, part.axis, arm, part)
            )
    return out


def drive_solids(
    arm: Arm, joint: Joint, span: float
) -> tuple[list[Solid], list[Solid], Solid]:
    """A rod drive's crank (frame on the shoulder axis, x along the forearm),
    rod (frame at the crank pin, x along the upper arm, `span` pin to pin) and
    lug (in the driven link's frame)."""
    d, bar = joint.drive, arm.arm.bar
    assert d
    alu = arm.materials["aluminium"].density
    arm_size = (d.crank + 0.02, bar[1], bar[0])
    crank = [
        Solid("crank", "box", arm_size, (-d.crank / 2, 0.0, 0.0), "x", "aluminium", alu)
    ]
    lug = Solid(
        "lug", "box", arm_size, (-d.crank / 2, d.offset, 0.0), "x", "aluminium", alu
    )
    end = Part((0.0, 0.0, 0.0), mass=d.rod_end, material=d.material)
    rod = [
        Solid(
            "rod",
            "tube",
            (d.rod[0] / 2, d.rod[1] / 2, span - 0.05),
            (span / 2, 0.0, 0.0),
            "x",
            d.material,
            arm.materials[d.material].density,
        ),
        _lump("end0", "box", (0.03, 0.012, 0.012), (0.0, 0.0, 0.0), "x", arm, end),
        _lump("end1", "box", (0.03, 0.012, 0.012), (span, 0.0, 0.0), "x", arm, end),
    ]
    return crank, rod, lug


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
        parent, at = j.link, arm.link_of(j).end
    for i, j in enumerate(arm.joints):
        if not j.drive:
            continue
        d, base, mid = j.drive, arm.joints[i - 2], arm.joints[i - 1]
        span = arm.link_of(mid).length
        crank, rod, lug = drive_solids(arm, j, span)
        crank_at = _add(arm.link_of(base).end, (0.0, d.offset, 0.0))
        pin, lug_at = (-d.crank, 0.0, 0.0), (-d.crank, d.offset, 0.0)
        bodies[j.link].append(lug)
        if closed:
            crank_body, rod_body = f"{j.name}_crank", f"{j.name}_rod"
            bodies[crank_body], bodies[rod_body] = crank, rod
            hinges += [
                Hinge(
                    crank_body, base.link, crank_body, mid.axis, crank_at, driven=True
                ),
                Hinge(f"{j.name}_pin", crank_body, rod_body, mid.axis, pin),
                Hinge(
                    f"{j.name}_lug",
                    rod_body,
                    j.link,
                    mid.axis,
                    (span, 0.0, 0.0),
                    lug_at,
                    closes=True,
                ),
            ]
        else:
            half = Part(
                (0.0, 0.0, 0.0), mass=sum(s.mass for s in rod) / 2, material=d.material
            )
            cube = (0.02, 0.02, 0.02)
            bodies[base.link] += [replace(s, at=_add(s.at, crank_at)) for s in crank]
            bodies[base.link].append(
                _lump("rod_half", "box", cube, _add(crank_at, pin), "x", arm, half)
            )
            bodies[j.link].append(
                _lump("rod_half", "box", cube, lug_at, "x", arm, half)
            )
    return bodies, hinges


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
