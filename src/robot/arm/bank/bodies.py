"""One ordered set of cuts for the printable solids and SolidCraft."""

import math
from dataclasses import dataclass, field

from manifold3d import Manifold as M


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

    def place(self, l):
        self.solid = l.place(self.solid)
        self.steps.append(
            {
                "command": "solid.move",
                "params": {
                    "name": self.name + " placement",
                    "bodies": [self.name],
                    "angle": -90 if l.parallel else l.angle,
                    "axis": [0, 0, 1] if l.parallel else [0, 1, 0],
                    "translate": [l.origin, 0, l.station],
                },
            }
        )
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
