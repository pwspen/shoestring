"""The spec as solids: each link's tube, sandwich brackets, motors and lumps as
axis-aligned boxes, cylinders and tubes with a density. This is what the CAD
script and the simulator both compile from, so their masses agree exactly.
"""

import math
from dataclasses import dataclass

from robot.arm.spec import Arm, Link, Part, Vec

AXES = {"x": 0, "y": 1, "z": 2}


@dataclass(frozen=True)
class Solid:
    name: str
    shape: str  # box | cylinder | tube
    size: (
        Vec  # box: x, y, z; cylinder: (radius, length, 0); tube: (outer, inner, length)
    )
    at: Vec  # centre in the link frame
    axis: str  # a cylinder's or tube's
    material: str
    density: float

    @property
    def volume(self) -> float:
        if self.shape == "box":
            return math.prod(self.size)
        outer, inner, length = (
            self.size if self.shape == "tube" else (self.size[0], 0, self.size[1])
        )
        return math.pi * (outer**2 - inner**2) * length

    @property
    def mass(self) -> float:
        return self.density * self.volume

    @property
    def inertia(self) -> Vec:
        """Principal moments about the centre, in the link axes."""
        m = self.mass
        if self.shape == "box":
            x, y, z = self.size
            return (
                m * (y * y + z * z) / 12,
                m * (x * x + z * z) / 12,
                m * (x * x + y * y) / 12,
            )
        outer, inner, length = (
            self.size if self.shape == "tube" else (self.size[0], 0, self.size[1])
        )
        along = m * (outer**2 + inner**2) / 2
        across = along / 2 + m * length**2 / 12
        return tuple(along if a == AXES[self.axis] else across for a in range(3))  # type: ignore[return-value]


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
        out.append(
            Solid(
                "tube",
                "tube",
                (radius, radius - tube.wall, tube.length),
                (g.bracket + tube.length / 2, 0, 0),
                "x",
                tube.material,
                arm.materials[tube.material].density,
            )
        )
    for i, x in enumerate(link.brackets):
        # A PETG core wrapped round the tube end, two aluminium ears alongside
        # reaching from the pivot to the end of the clamp.
        inward = 1 if x < link.length / 2 else -1
        core_x = x + inward * (g.bracket + g.clamp / 2)
        ear_len = g.bracket + g.clamp + 0.02
        ear_x = x + inward * (ear_len / 2 - 0.02)
        petg, alu = arm.materials["petg"].density, arm.materials["aluminium"].density
        radius = tube.outer / 2
        out.append(
            Solid(
                f"core{i}",
                "tube",
                (radius + 0.004, radius, g.clamp),
                (core_x, 0, 0),
                "x",
                "petg",
                petg,
            )
        )
        for side in (1, -1):
            at = (ear_x, side * (radius + 0.004 + g.bar[1] / 2), 0.0)
            out.append(
                Solid(
                    f"ear{i}{'+' if side > 0 else '-'}",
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
            )  # type: ignore[arg-type]
        elif part.box:
            out.append(
                _lump(f"part{i}", "box", part.box, part.at, part.axis, arm, part)
            )
    return out


def mass_properties(parts: list[Solid]) -> tuple[float, Vec, list[list[float]]]:
    """Total mass, centre of mass and inertia tensor about it, link axes."""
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
    links = [arm.link_of(joint) for joint in arm.joints[1:]]
    props = [mass_properties(solids(arm, link)) for link in links]
    (m1, com1, _), upper = props[0], links[0]
    distal = sum(m for m, _, _ in props[1:])
    shoulder = g * (m1 * com1[0] + distal * upper.length)
    elbow, along = 0.0, 0.0
    for link, (m, com, _) in zip(links[1:], props[1:]):
        elbow += g * m * (along + com[0])
        along += link.length
    return shoulder, elbow
