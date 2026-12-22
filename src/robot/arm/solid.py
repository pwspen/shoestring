"""The bodies the compile targets share: axis-aligned boxes, cylinders and
tubes with a density, the hinges between bodies, and the lines of the bill of
materials. A solid cut from sheet keeps its `Placed` outline so the CAD can
draw the real shape; a printed one is flagged for export.
"""

import math
from dataclasses import dataclass, replace

from robot.arm.sheet import Placed
from robot.arm.spec import Vec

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
    sheet: Placed | None = None  # cut from sheet: the box is its bounds
    printed: bool = False  # a PETG part to export for printing

    cross_holes: tuple[
        tuple[float, float, float], ...
    ] = ()  # body-frame x, z, radius through the solid along y

    # Opposed blind bores in the Z faces of a box (radius, depth).
    end_bores: tuple[float, float] | None = None

    opacity: float = 1.0  # how the simulator draws it; less than 1 is see-through

    wall: float = 0.0  # rectangular hollow section, open along Z

    @property
    def volume(self) -> float:
        if self.sheet:
            return self.sheet.sheet.area * self.sheet.sheet.thickness
        if self.shape == "box":
            if self.wall:
                x, y, z = self.size
                t = self.wall
                return (
                    2
                    * t
                    * (
                        (x + y - 2 * t) * z
                        - sum(math.pi * r * r for _, _, r in self.cross_holes)
                    )
                )
            radius, depth = self.end_bores or (0, 0)
            return (
                math.prod(self.size)
                - 2 * math.pi * radius**2 * depth
                - self.size[1] * sum(math.pi * r**2 for _, _, r in self.cross_holes)
            )
        outer, inner, length = self._round
        volume = math.pi * (outer**2 - inner**2) * length
        # Wall depth grows slightly away from the crown. Average the
        # quadratic term of sqrt(R²-z²) across each small drill circle.
        for _, _, r in self.cross_holes:
            volume -= (
                2 * math.pi * r**2 * (outer - inner) * (1 + r**2 / (8 * outer * inner))
            )
        return volume

    @property
    def mass(self) -> float:
        return self.density * self.volume

    @property
    def _round(self) -> Vec:
        return self.size if self.shape == "tube" else (self.size[0], 0.0, self.size[1])

    @property
    def tensor(self) -> tuple[Vec, Vec, Vec]:
        x, y, z = self.inertia
        return ((x, 0, 0), (0, y, 0), (0, 0, z))

    @property
    def inertia(self) -> Vec:
        """Principal moments about the centre, in the body axes."""
        m = self.mass
        if self.shape == "box":
            x, y, z = self.size
            if self.wall:
                # Distribute the small drill losses uniformly along the section.
                u, v = x - 2 * self.wall, y - 2 * self.wall
                xx = (x**3 * y - u**3 * v) / (x * y - u * v)
                yy = (y**3 * x - v**3 * u) / (x * y - u * v)
                return (
                    m * (yy + z * z) / 12,
                    m * (xx + z * z) / 12,
                    m * (xx + yy) / 12,
                )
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
class BankPart:
    """Mid-stroke mass drawn by the bank's own CAD and mesh builders."""

    name: str
    mass: float
    at: Vec
    tensor: tuple[Vec, Vec, Vec]  # about at, in rolling forearm axes
    material: str
    cad_name: str | None = None  # distributed allowances have no separate geometry
    sheet = None


def primitives(parts):
    """Primitive solids only. The bank has its own detailed and swept geometry."""
    return [s for s in parts if isinstance(s, Solid)]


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
    armature: float = 0.0  # kg·m² of rotor turning with this hinge
    follows: str | None = None  # equal travel about the hinge's own axis
    closes: bool = False  # closes a kinematic loop, so not part of the tree


@dataclass(frozen=True)
class Item:
    """A bill-of-materials line: a bought part, how many, and where."""

    part: str
    qty: int
    where: str


@dataclass(frozen=True)
class Fastener(Item):
    """Hardware for the kit report. A pending connection has no selected size."""

    pending: bool = False


def lump(name: str, mass: float, at: Vec, material: str, size: float = 0.01) -> Solid:
    """A small cube standing in for parts that only matter by their mass."""
    return Solid(name, "box", (size, size, size), at, "x", material, mass / size**3)


def with_mass(solid: Solid, mass: float) -> Solid:
    """The same solid with its density set so it weighs `mass`."""
    return replace(solid, density=mass / solid.volume)


def add(a: Vec, b: Vec) -> Vec:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
