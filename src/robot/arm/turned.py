"""Local sections for small printed parts, shared by SolidCraft and Newton."""

import math
from dataclasses import dataclass
from functools import cached_property, lru_cache

import manifold3d as mf
import numpy as np

from robot.arm.solid import Solid
from robot.arm.spec import Vec

Point = tuple[float, float]


@dataclass(frozen=True)
class Section:
    """Radius vs axial distance for a turn, or a planar profile for an extrusion."""

    operation: str
    origin: Vec
    u: Vec
    v: Vec
    points: tuple[Point, ...]
    depth: float = 0
    # Index of the starting vertex, centre and signed sweep in radians.
    arcs: tuple[tuple[int, Point, float], ...] = ()

    def __post_init__(self):
        # Builders also pass NumPy vectors. Snapshot them for immutable keys.
        for field in ("origin", "u", "v"):
            object.__setattr__(self, field, tuple(getattr(self, field)))

    def segments(self):
        arcs = {i: (c, a) for i, c, a in self.arcs}
        for i, p in enumerate(self.points):
            q = self.points[(i + 1) % len(self.points)]
            mids = []
            if i in arcs:
                c, sweep = arcs[i]
                a = math.atan2(p[1] - c[1], p[0] - c[0])
                r = math.dist(p, c)
                mids = [
                    (c[0] + r * math.cos(b), c[1] + r * math.sin(b))
                    for b in np.linspace(a, a + sweep, 13)[1:-1]
                ]
            yield p, mids, q

    def mesh(self):
        pts = [p for start, mids, _ in self.segments() for p in (start, *mids)]
        if sum(p[0] * q[1] - q[0] * p[1] for p, q in zip(pts, pts[1:] + pts[:1])) < 0:
            pts.reverse()
        section = mf.CrossSection([pts])
        if self.depth:
            shape = section.extrude(self.depth)
            frame = [self.u, self.v, np.cross(self.u, self.v)]
        else:
            shape = mf.Manifold.revolve(section, quality=64)
            frame = [self.u, np.cross(self.v, self.u), self.v]
        return shape.transform(np.array([*frame, self.origin]).T)

    def commands(self, name, body, origin, mm):
        params = {"operation": self.operation, "name": name}
        if self.operation == "new":
            params["body_name"] = body
        else:
            params["targets"] = [body]
        plane = {
            "origin": mm(np.array(origin) + self.origin),
            "x_dir": list(self.u),
            "y_dir": list(self.v),
        }
        sketch = name + " profile"
        yield {"command": "sketch.create", "params": {"plane": plane, "name": sketch}}
        for p, mids, q in self.segments():
            if mids:
                yield {
                    "command": "sketch.arc.three_point",
                    "params": {
                        "start": mm(p),
                        "through": mm(mids[len(mids) // 2]),
                        "end": mm(q),
                    },
                }
            else:
                yield {"command": "sketch.line", "params": {"points": [mm(p), mm(q)]}}
        yield {"command": "sketch.finish", "params": {}}
        params["sketch"] = sketch
        if self.depth:
            yield {
                "command": "solid.extrude",
                "params": params | {"distance": 1000 * self.depth},
            }
        else:
            yield {
                "command": "solid.revolve",
                "params": params | {"axis": "y", "angle": 360},
            }


@lru_cache(maxsize=256)
def _geometry(sections: tuple[Section, ...]) -> mf.Manifold:
    """Keep one arm's profiles warm across bounds, mass and model builds."""
    initial, *rest = sections
    obj = initial.mesh()
    for s in rest:
        m = s.mesh()
        obj = obj + m if s.operation == "join" else obj - m
    return obj


@dataclass(frozen=True)
class Form(Solid):
    sections: tuple[Section, ...] = ()

    @cached_property
    def geometry(self):
        return _geometry(self.sections)

    @cached_property
    def volume(self):
        return self.geometry.volume()

    def commands(self, body, origin, mm):
        for i, s in enumerate(self.sections):
            yield from s.commands(f"{body} {i + 1}", body, origin, mm)
