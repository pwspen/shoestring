"""Optimize the printable drum web, then remesh and check its binary contours."""

from functools import lru_cache
from math import atan2, cos, radians, sin, tau

import ngsolve as ng
import numpy as np
from netgen.occ import Face, OCCGeometry, Pnt, SplineInterpolation, Wire, WorkPlane

from robot.arm.fea import density
from robot.arm.fea.elastic import Elastic

from .layout import TRAVEL, ZERO, P
from .traction import REFERENCE, limit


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


def web(d, pattern, h):
    r = 2 * d.r

    def disc(x, y, radius):
        return WorkPlane().MoveTo(x, y).Circle(radius).Face()

    shape = disc(0, 0, r) - disc(0, 0, 16)
    for loop in pattern:
        edge = spline(loop)
        shape -= Face(Wire([edge]))
    solid = shape.Extrude(7)
    solid.faces.Nearest(Pnt(16, 0, 3)).name = "fixed"
    solid.faces.Nearest(Pnt(r, 0, 3)).name = "rim"
    model = ng.Mesh(OCCGeometry(solid).GenerateMesh(maxh=h, curvaturesafety=1.3))
    return model


def loads(d, model):
    r = 2 * d.r
    region = model.Boundaries("rim")

    def patch(angle, half):
        # Normalize arc tractions on each actual mesh.
        f = ng.IfPos(ng.x * cos(angle) + ng.y * sin(angle) - r * cos(half), 1, 0)
        return f / ng.Integrate(f, model, definedon=region, order=6)

    def tangent(angle):
        return ng.CF((-sin(angle), cos(angle), 0))

    socket = atan2(-d.fore_offset, P.fore_seat)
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
        yield name, force


def solve(d, pattern, h):
    model = web(d, pattern, h)
    solver = Elastic(model, P.young, P.poisson, "fixed")
    metrics = {}
    for name, force in loads(d, model):
        load = solver.load()
        load += ng.InnerProduct(force, solver.v) * ng.ds("rim", bonus_intorder=4)
        values, _ = solver.solve(load)
        stress, _ = solver.stress()
        metrics[name] = {**values, **stress}
    return metrics


def design(d):
    model = web(d, (), 4)

    def editable(xy):
        r = np.linalg.norm(xy, axis=1)
        return (r > 19) & (r < 2 * d.r - 14)

    return density.optimize(
        model,
        "fixed",
        "rim",
        [f for _, f in loads(d, model)],
        editable,
        P.web_fraction,
        P.web_filter,
        P.young,
        P.poisson,
    )


def contours(d, points, volume, values):
    import shapely as sh
    from scipy.ndimage import gaussian_filter1d

    # Sample the filtered field only where a cut can be made. Leave the
    # rim, bearing boss, knot lands and socket roots intact.
    axis = np.arange(-2 * d.r, 2 * d.r, 1.0)
    xy = np.array(np.meshgrid(axis, axis)).reshape(2, -1).T
    r = np.linalg.norm(xy, axis=1)
    xy = xy[(r > P.web_land + 0.8) & (r < 2 * d.r - 16)]
    field = density.weights(points, xy, volume, P.web_filter) @ values
    for threshold in (0.50, 0.40, 0.35, 0.30, 0.25, 0.20, 0.10, 0.05):
        x, y = xy[field < threshold].T
        holes = sh.coverage_union_all(sh.box(x - 0.5, y - 0.5, x + 0.5, y + 0.5))
        f = P.web_round
        # Merge thin ligaments and remove slots too small to round.
        holes = holes.buffer(f).buffer(-2 * f).buffer(f)
        loops = []
        for region in sh.get_parts(holes):
            if region.area < 45 or region.interiors:
                continue
            curve = region.exterior
            samples = np.arange(0, curve.length, 1.0)
            path = sh.get_coordinates(sh.line_interpolate_point(curve, samples))
            path = gaussian_filter1d(path, P.web_smooth, axis=0, mode="wrap")
            loops.append(path[::3].tolist())
        if loops:
            yield threshold, loops


def spline(loop):
    return SplineInterpolation([Pnt(x, y, 0) for x, y in loop], periodic=True)


def holes(pattern):
    for loop in pattern:
        edge = spline(loop)
        yield np.array(
            [
                tuple(edge.Value(t))[:2]
                for t in np.linspace(
                    *edge.parameter_interval, int(edge.mass * 2), endpoint=False
                )
            ]
        )


@lru_cache
def optimize(d):
    points, volume, values, trace = design(d)
    # Reference from the previous build, evaluated under the same loads.
    angle = np.linspace(0, tau, 32, endpoint=False)
    old = [
        np.column_stack(
            (
                32 * cos(radians(a)) + 10.5 * np.cos(angle),
                32 * sin(radians(a)) + 10.5 * np.sin(angle),
            )
        ).tolist()
        for a in (20, 70, 120)
    ]
    baseline = {h: solve(d, (), h) for h in (9, 5)}
    previous = {h: solve(d, old, h) for h in baseline}
    trials = []
    for threshold, pattern in contours(d, points, volume, values):
        cutters = [rolled_cut(loop, 3.5, P.web_edge) for loop in holes(pattern)]
        lands = [d.anchor(s).land().rotate((0, 0, -ZERO)) for s in (-1, 1)]
        gap = min(tool.min_gap(land, 10) for tool in cutters for land in lands)
        if gap < 2:
            continue
        results = []
        for h, full in baseline.items():
            cut = solve(d, pattern, h)
            ratio = max(cut[k]["work_Nmm"] / v["work_Nmm"] for k, v in full.items())
            peak = max(v["vm_peak_MPa"] for v in cut.values()) / max(
                v["vm_peak_MPa"] for v in previous[h].values()
            )
            results.append(
                {
                    "mesh": h,
                    "solid": full,
                    "previous": previous[h],
                    "relieved": cut,
                    "worst": ratio,
                    "peak_ratio": peak,
                }
            )
            if ratio > P.work_ratio or peak > P.web_peak_ratio:
                break
        worst = max(row["worst"] for row in results)
        peak = max(row["peak_ratio"] for row in results)
        trials.append(
            {
                "threshold": threshold,
                "worst": worst,
                "windows": len(pattern),
                "peak_ratio": peak,
                "meshes": len(results),
            }
        )
        if worst <= P.work_ratio and peak <= P.web_peak_ratio:
            return {
                "selected": pattern,
                "land_gap": gap,
                "trials": trials,
                "results": results,
                "trace": trace,
                "editable": len(points),
            }
    raise ValueError("No rounded contour meets the web compliance budget")


def rolled_cut(outline, half, fillet):
    """Loft a through-tool with quarter rounds inside the validated contour."""
    from manifold3d import Manifold, Mesh, triangulate
    from shapely import Polygon

    n = len(outline)
    if not Polygon(outline).exterior.is_ccw:
        outline = outline[::-1]
    tangent = np.roll(outline, -1, axis=0) - np.roll(outline, 1, axis=0)
    inward = (
        np.column_stack((-tangent[:, 1], tangent[:, 0]))
        / np.linalg.norm(tangent, axis=1)[:, None]
    )
    theta = np.linspace(0, np.pi / 2, 9)
    profile = list(
        zip(half - fillet + fillet * np.sin(theta), fillet * np.cos(theta), strict=True)
    )
    profile.append((half + 1, 0))
    rings = []
    for z, offset in [(-z, q) for z, q in reversed(profile)] + profile:
        path = outline + offset * inward
        if not Polygon(path).is_valid:
            raise ValueError("Window radius too tight for the edge roll")
        rings.append(np.column_stack((path, np.full(n, z))))
    # Triangles of the outside strip and the two caps.
    i = np.arange(n * (len(rings) - 1))
    j = i + 1 - n * (i % n == n - 1)
    cap = triangulate([outline])
    faces = np.vstack(
        [
            np.column_stack((i, j, i + n)),
            np.column_stack((j, j + n, i + n)),
            cap[:, ::-1],
            cap + n * (len(rings) - 1),
        ]
    )
    tool = Manifold(Mesh(np.vstack(rings).astype("f"), faces.astype("uint32")))
    if tool.is_empty() or tool.volume() <= 0:
        raise ValueError("Invalid window cutter")
    return tool
