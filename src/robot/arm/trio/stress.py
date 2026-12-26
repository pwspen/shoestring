"""Taper comparison on the lift web, excluding the joint and clamp interfaces."""

import ngsolve as ng
import numpy as np
from netgen.occ import Pnt, WorkPlane

from robot.arm.fea.elastic import Elastic
from robot.arm.fea.geometry import mesh

from . import frame, links
from .layout import AXLE, P


def screen(width, h):
    length = P.seat - 19
    profile = (
        WorkPlane()
        .MoveTo(0, -28)
        .LineTo(length, -P.offset - width)
        .LineTo(length, -P.offset + width)
        .LineTo(0, 28)
        .Close()
    )
    solid = profile.Face().Extrude(P.web)
    solid.faces.Nearest(Pnt(0, 0, P.web / 2)).name = "root"
    solid.faces.Nearest(Pnt(length, -P.offset, P.web / 2)).name = "socket"
    solver = Elastic(mesh(solid, h), P.young, P.poisson, "root")
    load = solver.load()
    area = 2 * width * P.web
    # First moment of normal traction gives a pure end couple about Z.
    traction = ng.CF(
        (
            (-2 * P.pretension + 3 * P.torque * (ng.y + P.offset) / width**2) / area,
            -P.gravity / area,
            0,
        )
    )
    load += ng.InnerProduct(traction, solver.v) * ng.ds("socket")
    values, _ = solver.solve(load)
    vm, _ = solver.stress()
    return dict(width=width, h=h, volume=solid.mass, **values, **vm)


def study():
    return (
        [screen(w, h) for w in (28, 18, 12) for h in (9, 5)]
        + [cheek(w, h) for w in (20, 26, P.cheek_radius) for h in (9, 5)]
        + [fork(drop, h) for drop in (0, P.fork_drop) for h in (9, 5)]
    )


def cheek(radius, h):
    """Analytic tangent hull, clipped at the top of the pan floor."""
    from math import sqrt

    from netgen.occ import OCCGeometry

    from robot.arm import bench

    from .layout import housing

    slope = frame.side_slope(radius)
    c = 1 / sqrt(1 + slope**2)
    s = slope * c
    foot = radius + 13 * slope

    def disk(x, y, r):
        return WorkPlane().MoveTo(x, y).Circle(r).Face()

    quad = (
        WorkPlane()
        .MoveTo(-54 * c, -54 * s)
        .LineTo(-foot, 13 - P.height)
        .LineTo(foot, 13 - P.height)
        .LineTo(54 * c, -54 * s)
        .Close()
        .Face()
    )
    shape = quad + disk(0, 0, 54)
    shape = shape - disk(0, 0, 39)
    for x, y in housing():
        shape = shape - disk(x, y, bench.CLEAR / 2)
    solid = shape.Extrude(11)
    solid.faces.Nearest(Pnt(0, 13 - P.height, 5)).name = "root"
    for x, y in housing():
        solid.faces.Nearest(Pnt(x + bench.CLEAR / 2, y, 5)).name = "bores"
    model = ng.Mesh(OCCGeometry(solid).GenerateMesh(maxh=h, curvaturesafety=1))
    solver = Elastic(model, P.young, P.poisson, "root")
    load = solver.load()
    # Fit a distributed traction with specified total in-plane force and moment.

    b = ng.CF((1, 0, -ng.y, 0, 1, ng.x), dims=(2, 3))
    region = model.Boundaries("bores")
    gram = ng.Integrate(b.trans * b, model, definedon=region, order=4)
    coeff = np.linalg.solve(
        np.asarray(gram).reshape(3, 3), [2 * P.pretension, -P.gravity, -P.torque]
    )
    v = ng.CF((solver.v[0], solver.v[1]))
    load += ng.InnerProduct(b * ng.CF(tuple(coeff)), v) * ng.ds("bores")
    values, _ = solver.solve(load)
    vm, _ = solver.stress()
    return dict(width=radius, h=h, volume=solid.mass, **values, **vm)


def fork(drop, h):
    """Clamp the rail at the knee and apply the full bench resultant at the bore."""
    from netgen.occ import ArcOfCircle, Face, OCCGeometry, Segment, Vec, Wire

    top, bottom = links.rail(drop)

    def point(v):
        return Pnt(*v, 0)

    def edge(curve):
        a, b = point(curve[0]), point(curve[-1])
        if not drop:
            return Segment(a, b)
        return ArcOfCircle(a, point(curve[len(curve) // 2]), b)

    edges = [
        edge(bottom),
        ArcOfCircle(point(bottom[-1]), Pnt(14, 0, 0), point(top[-1])),
        edge(top[::-1]),
        Segment(point(top[0]), point(bottom[0])),
    ]
    section = Face(Wire(edges)) - WorkPlane().Circle(AXLE.bore).Face()
    body = section.Extrude(Vec(0, 0, P.fork_wall))
    body.faces.Nearest(Pnt(15 - P.support_seat, -P.offset, 6)).name = "root"
    body.faces.Nearest(Pnt(AXLE.bore, 0, 6)).name = "bore"
    model = ng.Mesh(OCCGeometry(body).GenerateMesh(maxh=h, curvaturesafety=1.5))
    solver = Elastic(model, P.young, P.poisson, "root")
    load = solver.load()
    area = ng.Integrate(1, model, definedon=model.Boundaries("bore"))
    traction = ng.CF((-2 * P.pretension, -P.gravity, P.gravity)) / area
    load += ng.InnerProduct(traction, solver.v) * ng.ds("bore")
    values, _ = solver.solve(load)
    vm, _ = solver.stress()
    return dict(width=drop, h=h, volume=body.mass, **values, **vm)


def seat(d, reinforced, h):
    """Local tangent section, X radial, Y across the lane, Z along the load."""
    from netgen.occ import Box, Cylinder, OCCGeometry, Vec, Y, Z

    from robot.arm.bench_drive import GROOVE

    from .anchor import BACKING, CROWN, KNOT

    height = d.anchor(1).height
    # Compare the sections at the knot face with the same 6 mm fixture depth.
    r = 2 * d.r
    backing, crown = (BACKING, CROWN) if reinforced else (5, P.groove_wall)
    origin = Pnt(-r, 0, 0)
    band = Cylinder(origin, Y, r + crown, P.rim_high) - Cylinder(
        origin, Y, r - backing, P.rim_high
    )
    section = band * Box(Pnt(-15, 0, 0), Pnt(4, P.rim_high, 6))
    floor = Cylinder(Pnt(0, height, -1), Z, GROOVE, 8)
    lip = GROOVE + 4 * d.flare(2)
    mouth = (
        WorkPlane()
        .MoveTo(0, height - GROOVE)
        .LineTo(4, height - lip)
        .LineTo(4, height + lip)
        .LineTo(0, height + GROOVE)
        .Close()
        .Face()
        .Extrude(Vec(0, 0, 6))
    )
    body = section - floor - mouth
    body.faces[Z > 5.99999].name = "fixture"
    body.faces[Z < 0.00001].name = "seat"
    model = ng.Mesh(OCCGeometry(body).GenerateMesh(maxh=h, curvaturesafety=2))
    solver = Elastic(model, P.young, P.poisson, "fixture")
    patch = ng.IfPos(KNOT**2 - ng.x**2 - (ng.y - height) ** 2, 1, 0)
    # Use the same surface quadrature for normalization as for traction.
    unit = solver.load()
    unit += patch * solver.v[2] * ng.ds("seat", bonus_intorder=6)
    unit.Assemble()
    translation = ng.GridFunction(solver.space)
    translation.Set(ng.CF((0, 0, 1)))
    area = float(ng.InnerProduct(unit.vec, translation.vec))
    load = solver.load()
    # Tight strand at the bench couple, giving no credit for rim friction.
    force = P.pretension + P.torque / (4 * d.r)
    load += (force / area) * patch * solver.v[2] * ng.ds("seat", bonus_intorder=6)
    metrics, _ = solver.solve(load)
    stress, _ = solver.stress()
    return dict(reinforced=reinforced, h=h, area=area, **metrics, **stress)


def socket_cheek(d, flared, h):
    """Compare one root under the same lateral load at the same section."""
    from manifold3d import CrossSection
    from netgen.occ import Box, OCCGeometry, Y

    if flared:
        pads = [(x, y, r) for x, y, r, _, _ in links.flare(d)]
        depth = min(pad[3] for pad in links.flare(d))
    else:
        pads = [
            (32, -43, 13),
            (48, -29, 9),
            (61, 3 - d.fore_offset, 15),
            (80, 1 - d.fore_offset, 11),
        ]
        depth = 8
    outline = CrossSection.batch_hull(
        [CrossSection.circle(r, quality=32).translate((x, y)) for x, y, r in pads]
    )
    points = outline.to_polygons()[0]
    trace = WorkPlane().MoveTo(*points[0])
    for point in points[1:]:
        trace = trace.LineTo(*point)
    root = trace.Close().Face().Extrude(depth)
    root = root * Box(Pnt(0, -65, -1), Pnt(110, 0, depth + 1))
    root -= WorkPlane().Circle(2 * d.r).Face().Extrude(depth)
    root.faces.Nearest(Pnt(41, -40, depth / 2)).name = "rim"
    root.faces[Y < -64.999].name = "load"
    model = ng.Mesh(OCCGeometry(root).GenerateMesh(maxh=h, curvaturesafety=1.3))
    solver = Elastic(model, P.young, P.poisson, "rim")
    load = solver.load()
    area = ng.Integrate(ng.CF(1), model, definedon=model.Boundaries("load"))
    load += P.gravity / area * solver.v[2] * ng.ds("load")
    metrics, _ = solver.solve(load)
    stress, _ = solver.stress()
    return dict(flared=flared, h=h, depth=depth, area=area, **metrics, **stress)
