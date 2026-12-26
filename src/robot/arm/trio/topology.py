"""Discrete web topology search on an annular solid, in N and mm."""

from functools import lru_cache
from math import atan2, cos, radians, sin, tau

import ngsolve as ng
from netgen.occ import OCCGeometry, Pnt, WorkPlane

from robot.arm.fea.elastic import Elastic

from .layout import TRAVEL, ZERO, P
from .traction import REFERENCE, limit

# Keep material in the socket sector. Search contiguous combinations
# of rounded through windows, preserving continuous hub and rim lands.
SITES = (20, 70, 120, 170, 220, 270)


def holes(pattern):
    return tuple((32 * cos(radians(a)), 32 * sin(radians(a)), 10.5) for a in pattern)


def cases(d):
    # Mean tension cases are theoretical. Vary tight side and wrap.
    mean = REFERENCE.preload
    delta = limit(d.r, 2 * d.half, mean, REFERENCE.friction) * 500 / d.r
    yield "equal", 0, mean, mean, 0, 0
    for q in (-TRAVEL, 0, TRAVEL):
        for sign in (1, -1):
            yield (
                f"drive {sign} at {ZERO + 360 * q:g}",
                q,
                mean + sign * delta,
                mean - sign * delta,
                0,
                0,
            )
    yield "gravity", -TRAVEL, P.pretension, P.pretension, 0, -P.gravity
    yield "side", 0, P.pretension, P.pretension, P.gravity, 0
    yield "stop", TRAVEL, P.pretension, P.pretension, 0, P.gravity


def solve(d, pattern, h):
    r = 2 * d.r

    def disc(x, y, radius):
        return WorkPlane().MoveTo(x, y).Circle(radius).Face()

    shape = disc(0, 0, r) - disc(0, 0, 16)
    for x, y, radius in holes(pattern):
        shape -= disc(x, y, radius)
    solid = shape.Extrude(7)
    solid.faces.Nearest(Pnt(16, 0, 3)).name = "fixed"
    solid.faces.Nearest(Pnt(r, 0, 3)).name = "rim"
    model = ng.Mesh(OCCGeometry(solid).GenerateMesh(maxh=h, curvaturesafety=1.3))
    solver = Elastic(model, P.young, P.poisson, "fixed")
    region = model.Boundaries("rim")

    def patch(angle, half):
        # Normalize arc tractions on each actual mesh.
        f = ng.IfPos(ng.x * cos(angle) + ng.y * sin(angle) - r * cos(half), 1, 0)
        return f / ng.Integrate(f, model, definedon=region, order=6)

    def tangent(angle):
        return ng.CF((-sin(angle), cos(angle), 0))

    socket = atan2(-d.fore_offset, P.fore_seat)
    metrics = {}
    for name, q, upper, lower, lateral, inplane in cases(d):
        force = patch(socket, 0.24) * (
            ng.CF((0, 0, lateral)) + tangent(socket) * (inplane - upper + lower)
        )
        for s, tension in ((1, upper), (-1, lower)):
            length = tau * (d.neutral_wrap + s * q)
            anchor = d.path(s, 2, d.neutral_wrap)[0] - radians(ZERO)
            # Integrated inward pressure T/R and the tangential knot pull.
            arc = patch(anchor + s * length / 2, length / 2)
            force -= arc * (tension * length / r) * ng.CF((ng.x, ng.y, 0))
            force += patch(anchor, 0.13) * s * tension * tangent(anchor)
        load = solver.load()
        load += ng.InnerProduct(force, solver.v) * ng.ds("rim", bonus_intorder=4)
        values, _ = solver.solve(load)
        stress, _ = solver.stress()
        metrics[name] = {**values, **stress}
    return metrics


@lru_cache
def optimize(d):
    # For each hole count try every placement of a fan of adjacent holes.
    # Keep the lightest fan meeting the work ceiling in every load case.
    baseline = {h: solve(d, (), h) for h in (9, 5)}
    trials = []
    for count in range(len(SITES), -1, -1):
        ranked = []
        for start in range(len(SITES) - count + 1):
            pattern = SITES[start : start + count]
            results = []
            for h, full in baseline.items():
                cut = solve(d, pattern, h) if pattern else full
                ratio = max(cut[k]["work_Nmm"] / v["work_Nmm"] for k, v in full.items())
                results.append(
                    {"mesh": h, "solid": full, "relieved": cut, "worst": ratio}
                )
            worst = max(row["worst"] for row in results)
            trials.append((pattern, worst))
            if worst <= P.work_ratio:
                ranked.append((worst, pattern, results))
        if ranked:
            _, selected, results = min(ranked)
            return {"trials": trials, "selected": selected, "results": results}
    raise ValueError("Invalid compliance budget")
