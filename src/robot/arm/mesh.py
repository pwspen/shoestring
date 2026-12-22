"""Each body's solids fused into one mesh per material, what the simulator
draws: sheet parts with their real outlines, corner arcs and holes, tubes with
their bores, and no faces left inside a body where parts overlap. Visual only:
mass, centre and inertia stay summed from the solids (`parts.mass_properties`),
since lumps and hardware blocks overlap on purpose.
"""

import math
from dataclasses import dataclass
from functools import lru_cache

import manifold3d as mf
import numpy as np

from robot.arm import sheet
from robot.arm.solid import BankPart, Solid, primitives
from robot.arm.spec import Arm
from robot.arm.turned import Form

Point = tuple[float, float]

SEGMENTS = 48  # straight pieces per full circle: cylinders, arcs and holes
# Euler angles in degrees turning manifold3d's z axis onto a solid's.
TURN = {"x": (0.0, 90.0, 0.0), "y": (-90.0, 0.0, 0.0), "z": (0.0, 0.0, 0.0)}


@dataclass(frozen=True)
class Mesh:
    """A closed triangle mesh in the body frame, metres."""

    material: str
    color: tuple[float, float, float]  # rgb, 0..1
    vertices: np.ndarray  # (n, 3)
    indices: np.ndarray  # (m, 3), counter-clockwise seen from outside
    normals: np.ndarray  # (n, 3), split at sharp edges
    volume: float
    opacity: float = 1.0  # 1 solid; less lets what's inside show through


def _arc(c: Point, r: float, a0: float, a1: float) -> list[Point]:
    """Points along the arc counter-clockwise from a0 to a1, the end left out."""
    sweep = (a1 - a0) % math.tau or math.tau
    n = max(1, math.ceil(sweep / (math.tau / SEGMENTS)))
    angles = [a0 + sweep * i / n for i in range(n)]
    return [(c[0] + r * math.cos(a), c[1] + r * math.sin(a)) for a in angles]


def _wound(points: list[Point], clockwise: bool) -> list[Point]:
    area = sum(
        p[0] * q[1] - q[0] * p[1] for p, q in zip(points, points[1:] + points[:1])
    )
    return points[::-1] if (area < 0) != clockwise else points


def contours(part: sheet.Sheet) -> list[list[Point]]:
    """The outline counter-clockwise, then each hole clockwise, as polygons."""
    segments = part.segments()
    # The outline's arcs are stored counter-clockwise, whichever way the
    # outline runs through them; start at a line so each arc's direction can
    # be read off where the previous piece ended.
    lines = [i for i, s in enumerate(segments) if s[0] == "line"]
    if lines:
        segments = segments[lines[0] :] + segments[: lines[0]]
    outer: list[Point] = []
    for seg in segments:
        if seg[0] == "line":
            outer.append(seg[1])
        elif seg[0] == "arc":
            _, c, r, a0, a1, _ = seg
            points = _arc(c, r, a0, a1)
            end = (c[0] + r * math.cos(a1), c[1] + r * math.sin(a1))
            if outer and math.dist(outer[-1], points[0]) > math.dist(outer[-1], end):
                points = [end, *points[:0:-1]]
            outer += points
        else:
            _, c, r = seg
            outer += _arc(c, r, 0.0, math.tau)
    holes = [_arc(h.at, h.diameter / 2, 0.0, math.tau) for h in part.holes]
    holes.extend(contours(w)[0] for w in part.windows)
    return [_wound(outer, False)] + [_wound(h, True) for h in holes]


def _sheet(placed: sheet.Placed) -> mf.Manifold:
    part = placed.sheet
    polygons = [
        _wound([placed.to_plane(p) for p in c], i > 0)  # a mirror flips the winding
        for i, c in enumerate(contours(part))
    ]
    solid = mf.CrossSection(polygons).extrude(part.thickness)  # (u, v, 0..t)
    if placed.plane == "YZ":  # (u,v,w) -> (w,u,v)
        return solid.rotate((90.0, 0.0, 90.0)).translate((placed.offset, 0.0, 0.0))
    if placed.plane == "XZ":  # (u, v, w) -> (u, -w, v), then the lower face to offset
        return solid.rotate((90.0, 0.0, 0.0)).translate(
            (0.0, placed.offset + part.thickness, 0.0)
        )
    return solid.translate((0.0, 0.0, placed.offset))


def _solid(s: Solid) -> mf.Manifold:
    if isinstance(s, Form):
        return s.geometry
    if s.sheet:
        return _sheet(s.sheet)
    if s.shape == "box":
        shape = mf.Manifold.cube(s.size, center=True).translate(s.at)
        depth = s.size[1]
        if s.wall:
            x, y, z = s.size
            shape -= mf.Manifold.cube(
                (x - 2 * s.wall, y - 2 * s.wall, z * 1.01), center=True
            ).translate(s.at)
        if s.end_bores:
            r, h = s.end_bores
            x, y, z = s.at
            for sign in (-1, 1):
                cutter = mf.Manifold.cylinder(h, r, r, SEGMENTS, center=True)
                shape -= cutter.translate((x, y, z + sign * (s.size[2] - h) / 2))
    else:
        outer, inner, length = s._round
        shape = mf.Manifold.cylinder(length, outer, outer, SEGMENTS, center=True)
        if inner:  # the bore a touch longer, so it cuts clean through both ends
            bore = mf.Manifold.cylinder(
                length * 1.01, inner, inner, SEGMENTS, center=True
            )
            shape -= bore
        shape = shape.rotate(TURN[s.axis]).translate(s.at)
        depth = 2 * outer
    for x, z, radius in s.cross_holes:
        cutter = mf.Manifold.cylinder(
            depth * 1.01, radius, radius, SEGMENTS, center=True
        )
        shape -= cutter.rotate(TURN["y"]).translate((x, s.at[1], z))
    return shape


@lru_cache(maxsize=64)
def _fused(solids: tuple[Solid, ...]):
    """Reuse the immutable geometry when only payload, solver or colour changes."""
    shape = mf.Manifold.batch_boolean([_solid(s) for s in solids], mf.OpType.Add)
    # Preserve the existing precision of each path. Turned profiles use the
    # original solid directly, primitives use the round-tripped triangle mesh.
    if not any(isinstance(s, Form) for s in solids):
        shape = mf.Manifold(shape.to_mesh())
    return shape.calculate_normals().to_mesh(), shape.volume()


def meshes(arm: Arm, solids: list[Solid | BankPart]) -> list[Mesh]:
    """`solids` fused per material and opacity, in the order they first appear:
    a see-through part stays its own mesh, else its neighbours would fade too."""
    groups: dict[tuple[str, float], list[Solid]] = {}
    for s in primitives(solids):
        groups.setdefault((s.material, s.opacity), []).append(s)
    result = [
        _colored_mesh(
            material, arm.materials[material].color, *_fused(tuple(shapes)), opacity
        )
        for (material, opacity), shapes in groups.items()
    ]
    if any(isinstance(s, BankPart) for s in solids):
        result.extend(arm.bank_model.visuals)
    return result


def surface(arm: Arm, material: str, shape: mf.Manifold, opacity: float = 1.0) -> Mesh:
    """Colour a solid and split its normals at sharp edges."""
    return colored_surface(material, arm.materials[material].color, shape, opacity)


def colored_surface(
    material: str, color_hex: str, shape: mf.Manifold, opacity: float = 1.0
) -> Mesh:
    return _colored_mesh(
        material,
        color_hex,
        shape.calculate_normals().to_mesh(),
        shape.volume(),
        opacity,
    )


def _colored_mesh(material, color_hex, mesh, volume, opacity):
    # Each caller gets independent arrays even when the native mesh is shared.
    hex_ = color_hex.lstrip("#")
    color = tuple(int(hex_[i : i + 2], 16) / 255 for i in (0, 2, 4))
    return Mesh(
        material,
        color,  # type: ignore[arg-type]
        np.ascontiguousarray(mesh.vert_properties[:, :3], dtype=np.float32),
        np.array(mesh.tri_verts, dtype=np.int32, order="C", copy=True),
        np.ascontiguousarray(mesh.vert_properties[:, 3:6], dtype=np.float32),
        volume,
        opacity,
    )
