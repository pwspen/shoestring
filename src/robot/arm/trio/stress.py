"""Taper comparison on the lift web, excluding the joint and clamp interfaces."""

import ngsolve as ng
from netgen.occ import Pnt, WorkPlane

from robot.arm.fea.elastic import Elastic
from robot.arm.fea.geometry import mesh

from .layout import P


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
    return [screen(w, h) for w in (28, 18, 12) for h in (9, 5)] + [
        cheek(w, h) for w in (20, 26, P.cheek_radius) for h in (9, 5)
    ]


def cheek(radius, h):
    """Analytic tangent hull, clipped at the top of the pan floor."""
    from math import sqrt

    from netgen.occ import OCCGeometry

    from robot.arm import bench

    from .layout import housing

    span = P.height - radius
    s = (54 - radius) / span
    c = sqrt(1 - s * s)

    def disk(x, y, r):
        return WorkPlane().MoveTo(x, y).Circle(r).Face()

    quad = (
        WorkPlane()
        .MoveTo(-54 * c, -54 * s)
        .LineTo(-radius * c, -span - radius * s)
        .LineTo(radius * c, -span - radius * s)
        .LineTo(54 * c, -54 * s)
        .Close()
        .Face()
    )
    shape = quad + disk(0, 0, 54) + disk(0, -span, radius)
    shape = shape * WorkPlane().MoveTo(-60, 13 - P.height).Rectangle(120, 170).Face()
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
    import numpy as np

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
