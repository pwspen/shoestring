"""Exact sheet edges in OCC. Lengths in the solid and mesh are mm."""

import math

import ngsolve as ng
from netgen.occ import (
    ArcOfCircle,
    Face,
    OCCGeometry,
    Pnt,
    Segment,
    Vec,
    Wire,
    WorkPlane,
)

from robot.arm.sheet import Sheet


def point(xy):
    return Pnt(xy[0] * 1000, xy[1] * 1000, 0)


def profile(p: Sheet):
    if p.disc:
        return WorkPlane().Circle(p.disc * 500).Face()
    segments = p.segments()
    # Sheet arcs are always CCW for DXF. Walk each from the connected end.
    i = next((i for i, s in enumerate(segments) if s[0] == "line"), 0)
    edges = []
    last = segments[i][1] if segments[i][0] == "line" else p.outline[0]
    for seg in segments[i:] + segments[:i]:
        if seg[0] == "line":
            _, start, last = seg
            edges.append(Segment(point(start), point(last)))
        else:
            _, (x, y), r, a, b, mid = seg
            start, end = [(x + r * math.cos(t), y + r * math.sin(t)) for t in (a, b)]
            if math.dist(last, end) < math.dist(last, start):
                start, end = end, start
            edges.append(ArcOfCircle(point(start), point(mid), point(end)))
            last = end
    return Face(Wire(edges))


def solid(p: Sheet):
    face = profile(p)
    for w in p.windows:
        face = face - profile(w)
    for h in p.holes:
        x, y = h.at
        face = (
            face
            - WorkPlane().MoveTo(x * 1000, y * 1000).Circle(h.diameter * 500).Face()
        )
    # Explicit direction also keeps clockwise profiles on the positive z side.
    part = face.Extrude(Vec(0, 0, p.thickness * 1000))
    if len(part.solids) != 1 or not math.isclose(
        part.mass, p.area * p.thickness * 1e9, rel_tol=1e-4
    ):
        raise ValueError("disconnected sheet, intersecting cuts or inconsistent area")
    # Label by geometry, independent of OCC face order and mesh refinement.
    for i, h in enumerate(p.holes):
        x, y = h.at
        part.faces.Nearest(
            Pnt((x + h.diameter / 2) * 1000, y * 1000, p.thickness * 500)
        ).name = f"bore{i}"
    for w in p.windows:
        if w.name == "slot":
            for a, b in zip(w.outline, w.outline[1:] + w.outline[:1], strict=True):
                part.faces.Nearest(
                    Pnt((a[0] + b[0]) * 500, (a[1] + b[1]) * 500, p.thickness * 500)
                ).name = "tab"
    return part


def mesh(body, h: float):
    # Refine the circumference as well as the plate interior.
    geo = OCCGeometry(body)
    return ng.Mesh(geo.GenerateMesh(maxh=h, curvaturesafety=max(2, 12 / h)))
