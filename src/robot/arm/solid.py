"""The bodies the compile targets share: axis-aligned boxes, cylinders and
tubes with a density, the hinges between bodies, and the lines of the bill of
materials. A solid cut from sheet keeps its `Placed` outline so the CAD can
draw the real shape; a printed one is flagged for export.
"""

import math
from dataclasses import dataclass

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
    channel: float = 0.0  # a box's round channel along `axis`, radius
    channel_at: Vec = (0.0, 0.0, 0.0)  # the channel's centre in the body frame

    @property
    def volume(self) -> float:
        if self.shape == "box":
            return math.prod(self.size) - self._channel_volume
        outer, inner, length = self._round
        return math.pi * (outer**2 - inner**2) * length

    @property
    def _channel_volume(self) -> float:
        """The channel's volume inside the box: its section's overlap with the
        box's section, in strips across one in-plane axis."""
        if not self.channel:
            return 0.0
        along = AXES[self.axis]
        u, v = [k for k in range(3) if k != along]
        cu, cv = self.channel_at[u] - self.at[u], self.channel_at[v] - self.at[v]
        hu, hv = self.size[u] / 2, self.size[v] / 2
        r, n, area = self.channel, 400, 0.0
        for i in range(n):
            x = cu - r + (i + 0.5) * 2 * r / n
            if abs(x) > hu:
                continue
            h = math.sqrt(max(r * r - (x - cu) ** 2, 0.0))
            lo, hi = max(cv - h, -hv), min(cv + h, hv)
            area += max(hi - lo, 0.0) * 2 * r / n
        return area * self.size[along]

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
    armature: float = 0.0  # kg·m² of rotor turning with this hinge
    closes: bool = False  # closes a kinematic loop, so not part of the tree


@dataclass(frozen=True)
class Item:
    """A bill-of-materials line: a bought part, how many, and where."""

    part: str
    qty: int
    where: str


def lump(name: str, mass: float, at: Vec, material: str, size: float = 0.01) -> Solid:
    """A small cube standing in for parts that only matter by their mass."""
    return Solid(name, "box", (size, size, size), at, "x", material, mass / size**3)


def with_mass(solid: Solid, mass: float) -> Solid:
    """The same solid with its density set so it weighs `mass`."""
    probe = Solid(
        solid.name, solid.shape, solid.size, solid.at, solid.axis, solid.material, 1.0
    )
    return Solid(
        solid.name,
        solid.shape,
        solid.size,
        solid.at,
        solid.axis,
        solid.material,
        mass / probe.volume,
        solid.sheet,
        solid.printed,
        solid.channel,
        solid.channel_at,
    )


def add(a: Vec, b: Vec) -> Vec:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
