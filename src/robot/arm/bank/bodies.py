"""One ordered set of cuts for the printable solids and SolidCraft."""

import math
from dataclasses import dataclass, field

from manifold3d import CrossSection
from manifold3d import Manifold as M

from robot.arm import catalog

FRAME = "#325572"
ACCENT = "#eb8739"
METAL = "#a4bdca"


def spin(p, angle):
    x, y, z = p
    c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    return (x * c - y * s, x * s + y * c, z)


@dataclass
class Body:
    name: str
    color: str
    solid: M = field(default_factory=M)
    steps: list = field(default_factory=list)

    def add(self, m, kind, label, cut, **dims):
        if not self.steps:
            op = {"operation": "new", "body_name": self.name}
            self.solid = m
        else:
            op = {"operation": "cut" if cut else "join", "targets": [self.name]}
            self.solid = self.solid - m if cut else self.solid + m
        self.steps.append(
            {
                "command": "solid." + kind,
                "params": {"name": self.name + " " + label, **dims, **op},
            }
        )
        return self

    def box(self, corner, size, label="blank", cut=False):
        return self.add(
            M.cube(size).translate(corner),
            "box",
            label,
            cut,
            corner=corner,
            length=size[0],
            width=size[1],
            height=size[2],
        )

    def pin(self, base, r, h, label="blank", axis=(0, 0, 1), cut=False):
        m = M.cylinder(h, r, quality=96 if r > 15 else 48)
        x, y, z = axis
        m = m.rotate(
            (0, math.degrees(math.acos(z)), math.degrees(math.atan2(y, x)))
        ).translate(base)
        return self.add(
            m, "cylinder", label, cut, base=base, radius=r, height=h, axis=axis
        )

    def prism(self, points, start, depth, label, *, yz=False, cut=False):
        """Extrude an XY profile or a YZ gusset along its positive normal."""
        shape = CrossSection(points).extrude(depth)
        if yz:
            shape = shape.transform(((0, 0, 1, start), (1, 0, 0, 0), (0, 1, 0, 0)))
        else:
            shape = shape.translate((0, 0, start))
        sketch = f"{self.name} {label} outline"
        self.add(shape, "extrude", label, cut, sketch=sketch, distance=depth)
        feature = self.steps.pop()
        self.steps.append(
            {
                "command": "sketch.create",
                "params": {
                    "name": sketch,
                    "plane": "YZ" if yz else "XY",
                    "offset": start,
                },
            }
        )
        for a, b in zip(points, points[1:] + points[:1]):
            self.steps.append({"command": "sketch.line", "params": {"points": [a, b]}})
        self.steps.append({"command": "sketch.finish", "params": {}})
        self.steps.append(feature)
        return self

    def index(self, angle):
        self.solid = self.solid.rotate((0, 0, angle))
        self.steps.append(
            {
                "command": "solid.move",
                "params": {
                    "name": f"{self.name} index {len(self.steps)}",
                    "bodies": [self.name],
                    "angle": angle,
                    "axis": [0, 0, 1],
                },
            }
        )


def screw(name, seat, length, key="m3", axis=(0, 0, 1), tapped=False):
    """Axis points from the tip to the head. Represent tapped threads at minor OD."""
    bolt = catalog.load().bolts[key]
    tip = tuple(p - length * d for p, d in zip(seat, axis, strict=True))
    radius = (bolt.tap_drill if tapped else bolt.diameter) * 500
    return (
        Body(name, METAL)
        .pin(tip, radius, length, axis=axis)
        .pin(seat, bolt.head[0] * 500, bolt.head[1] * 1000, "head", axis)
    )
