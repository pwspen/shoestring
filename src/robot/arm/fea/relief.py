"""Cut proposals on the existing shoulder and counterbalance sheets. Geometry in m."""

import math
from dataclasses import replace

from scipy.optimize import bisect
from shapely import Point, Polygon, box, maximum_inscribed_circle

from robot.arm import catalog, hubs
from robot.arm.mesh import contours
from robot.arm.sheet import Hole


def web_sheet(arm):
    return next(
        s.sheet.sheet
        for s in hubs.frame(arm, hubs.layout(arm))
        if s.sheet and s.sheet.sheet.name == "balance_web"
    )


def sheets(arm):
    layout = hubs.layout(arm)
    return (
        hubs.side_sheet(arm, layout),
        hubs.plate_sheet(arm, layout),
        hubs.balance_mount(arm).plate,
        web_sheet(arm),
    )


def blank(arm, p):
    """Transfer the leg cutouts to both ends of the developed U."""
    if p.name != "turret_side":
        return p
    layout = hubs.layout(arm)
    flat = hubs.turret_flat(arm, layout)
    tip = p.bounds[1][1]
    length = flat.bounds[1][0]
    cuts = []
    for h in p.holes[len(hubs.side_sheet(arm, layout).holes) :]:
        u = tip - h.at[1]
        cuts.extend(replace(h, at=(x, h.at[0])) for x in (u, length - u))
    return replace(flat, holes=flat.holes + tuple(cuts))


def clearance(arm, p):
    stock = catalog.load().sheets[p.stock]
    return stock.min_edge if stock.bend else max(arm.frame_study.web, stock.min_edge)


def zone(arm, p):
    """Space for cut material. Protect assembly footprints as well as bores."""
    c = catalog.load()
    gap = clearance(arm, p)
    area = Polygon(contours(p)[0]).buffer(-gap)
    for hole in p.holes:
        area -= Point(hole.at).buffer(hole.diameter / 2 + gap, quad_segs=64)
    motor = c.motors["gim8108"]
    if p.name == "turret_side":
        bend = blank(arm, p).bends[0][0][0]
        lower = p.bounds[1][1] - bend + arm.frame_study.bend_clearance * p.thickness
        # Confine proposals to the straight neck, away from both tangent blends.
        area &= box(
            -arm.arm.turret_width / 2 + gap,
            lower,
            arm.arm.turret_width / 2 - gap,
            p.outline[2][1] - gap,
        )
        area -= Point(0, 0).buffer(motor.housing[0] / 2, quad_segs=128)
    elif p.name == "shoulder_plate":
        area -= Point(0, 0).buffer(
            c.bearings[hubs.RING_BEARING].bore / 2, quad_segs=128
        )
    elif p.name == "balance_plate":
        b = arm.balance
        area -= Point(0, 0).buffer(motor.boss[0] / 2, quad_segs=128)
        for part in hubs.angle_feet(arm, hubs.layout(arm)) + hubs.pan_stop(arm, False):
            placed = part.sheet
            if placed.plane == "XY":
                area -= Polygon([placed.to_plane(x) for x in placed.sheet.outline])
        dx, dy, _ = c.adjuster.motor
        for lane in (b.lift.lane, b.crank.lane):
            area -= box(
                -b.rear - dx / 2, lane - dy / 2, -b.rear + dx / 2, lane + dy / 2
            )
            x = -b.rear - b.guide_offset
            g = c.adjuster.guide_width / 2
            area -= box(x - g, lane - g, x + g, lane + g)
            area -= Point(-b.spring_back, lane).buffer(
                (b.lift if lane == b.lift.lane else b.crank).stock.outer / 2
            )
        # Preserve the base footprint and chock soles at the front.
        area -= Polygon(hubs.base_sheet(arm, hubs.layout(arm)).outline)
        for part in hubs.frame(arm, hubs.layout(arm)):
            placed = part.sheet
            if placed.sheet.name.endswith("_chock"):
                (xmin, _), (xmax, _) = placed.sheet.bounds
                area -= box(
                    xmin, placed.offset, xmax, placed.offset + placed.sheet.thickness
                )
        # Land below the twin web plates.
        t = c.sheets[arm.arm.web_sheet].thickness
        area -= box(p.bounds[0][0], -t, arm.stops.brace_x, t)
    return area


def circles(arm, p):
    """Greedily pack the largest remaining circles. Keep a buffer for tessellation."""
    area = zone(arm, p)
    gap = clearance(arm, p)
    cuts = []
    while not area.is_empty and len(cuts) < 10:
        line = maximum_inscribed_circle(area, tolerance=0.00002)
        r = math.floor((line.length - 0.0001) * 10000) / 10000
        if r < p.thickness:
            break
        centre = tuple(round(v, 5) for v in line.coords[0])
        cuts.append(Hole(centre, 2 * r, "plain", "trial relief"))
        area -= Point(centre).buffer(r + gap, quad_segs=64)
    return tuple(cuts)


def rounded(w, offset, r):
    """Parallel offset of a triangular window followed by a tool-radius fillet."""
    poly = Polygon(w.outline).buffer(offset, join_style="mitre", mitre_limit=100)
    vertices = tuple(poly.exterior.coords[:-1])
    if len(vertices) != 3:
        raise ValueError("expected triangular web windows")
    return replace(w, outline=vertices, corners=r)


def core(w):
    # Rounded triangle = inset triangle plus a disc of the corner radius.
    return Polygon(w.outline).buffer(-w.corners)


def grow(arm, p, order):
    """Spend available web width one window at a time, trying different orders."""
    r = p.thickness
    windows = [rounded(w, 0, r) for w in p.windows]
    boundary = Polygon(p.outline).boundary
    gap = clearance(arm, p)
    for i in order:

        def margin(delta, i=i):
            q = core(rounded(p.windows[i], delta, r))
            return (
                min(
                    q.distance(boundary),
                    *(q.distance(Point(h.at)) - h.diameter / 2 for h in p.holes),
                    *(q.distance(core(w)) - r for j, w in enumerate(windows) if j != i),
                )
                - r
                - gap
            )

        if margin(0) < 0:
            raise ValueError("existing web violates proposed minimum ligament")
        delta = bisect(margin, 0, p.bounds[1][1] - p.bounds[0][1], xtol=1e-7)
        windows[i] = rounded(p.windows[i], max(0, delta - 0.0001), r)
    return tuple(windows)


def variants(arm, p):
    """Sample window size and location separately for each fabrication process."""
    if p.name == "balance_web":
        order = list(range(len(p.windows)))
        for prefix, indices in (("lower", order), ("upper", order[::-1])):
            full = grow(arm, p, indices)
            for percent in (100, 70, 45, 25, 15):
                windows = []
                for w, q in zip(p.windows, full, strict=True):
                    # Edge distance is the parallel offset, even for acute corners.
                    offset = Polygon(w.outline).boundary.distance(
                        Polygon(q.outline).boundary
                    )
                    windows.append(rounded(w, offset * percent / 100, p.thickness))
                candidate = replace(p, windows=tuple(windows))
                if candidate.mass < p.mass:
                    yield f"{prefix}_{percent}", candidate
        return
    cuts = circles(arm, p)
    if not cuts:
        return
    if p.name == "turret_side":
        # Pair left and right. Use only cuts that fit in both orientations.
        area = zone(arm, p)
        matched = []
        for h in cuts:
            x, y = h.at
            if x <= 0:
                continue
            r = min(
                h.diameter / 2,
                area.boundary.distance(Point(-x, y)) - 0.0001,
                x - clearance(arm, p) / 2,
            )
            r = math.floor((r + 1e-10) * 10000) / 10000
            if r >= p.thickness and area.contains(Point(-x, y)):
                matched.extend(
                    (replace(h, diameter=2 * r), replace(h, at=(-x, y), diameter=2 * r))
                )
        cuts = tuple(matched)
        groups = {"neck": cuts, "outer": cuts[:2], "inner": cuts[2:]}
    else:
        split = -arm.balance.rear
        groups = {
            "all": cuts,
            "aft": tuple(h for h in cuts if h.at[0] < split),
            "waist": tuple(h for h in cuts if split < h.at[0] < 0),
            "rear_pair": tuple(
                h
                for h in cuts
                if h.at[0] < split and abs(h.at[1]) < arm.balance.lift.lane
            ),
        }
    seen = set()
    for label, holes in groups.items():
        for scale in (1.0, 0.75):
            trial = tuple(
                replace(h, diameter=round(h.diameter * scale, 5))
                for h in holes
                if h.diameter * scale >= 2 * p.thickness
            )
            if trial and trial not in seen:
                yield f"{label}_{scale * 100:.0f}", replace(p, holes=p.holes + trial)
                seen.add(trial)


def feedback(p, layouts, penalty):
    """Try sizes near the stiffness boundary found by the first FE sweep."""
    if p.name == "balance_web":
        for prefix in ("upper", "lower"):
            lo, hi = 0.0, 1.0
            full = layouts.get(f"{prefix}_100")
            if full is None:
                continue
            for name, value in penalty.items():
                if name.startswith(prefix + "_"):
                    scale = int(name.split("_")[1]) / 100
                    if value <= 1:
                        lo = max(lo, scale)
                    else:
                        hi = min(hi, scale)
            if not lo < hi:
                continue
            scale = (lo + hi) / 2
            windows = tuple(
                rounded(
                    w,
                    scale
                    * Polygon(w.outline).boundary.distance(Polygon(q.outline).boundary),
                    p.thickness,
                )
                for w, q in zip(p.windows, full.windows, strict=True)
            )
            yield f"{prefix}_mid", replace(p, windows=windows)
    elif p.name == "balance_plate" and "waist_75" in penalty and "aft_100" in penalty:
        # Estimate smaller waist cuts by assuming the compliance change
        # scales with removed area, then re-solve the combined layout.
        aft = layouts["aft_100"]
        if penalty["aft_100"] >= 1 or penalty["waist_75"] <= 1:
            return
        waist = layouts["waist_75"].holes[len(p.holes) :]
        scale = math.sqrt((1 - penalty["aft_100"]) / penalty["waist_75"])
        for name, factor in (("combined", 1.0), ("conservative", 0.85)):
            trial = tuple(
                replace(h, diameter=round(h.diameter * scale * factor, 5))
                for h in waist
                if h.diameter * scale * factor >= 2 * p.thickness
            )
            if trial:
                yield name, replace(aft, holes=aft.holes + trial)
