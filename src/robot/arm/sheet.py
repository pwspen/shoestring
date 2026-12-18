"""Flat parts cut from sheet: an outline with rounded corners and holes, in the
part's own plane, in metres. An empty stock key keeps a profile out of the
cut order. `Placed` puts it in a link's frame. `dxf` writes the cut file, `segments`
gives the outline as lines and arcs for any drawer. `wrap` makes an outline
from the holes alone, the way a rope pulled tight round them would.

Hole kinds: `clearance` (a bolt passes), `tap` (cut at the tap drill, tapped by
the cutter), `seat` (cut under size, reamed to a bearing's outer), `plain`.
"""

import math
from dataclasses import dataclass

Point = tuple[float, float]


@dataclass(frozen=True)
class Hole:
    at: Point
    diameter: float
    kind: str = "clearance"
    note: str = ""
    pilot: float | None = None  # DXF only, when the assembled bore is finished


@dataclass(frozen=True)
class Sheet:
    name: str
    stock: str  # catalog key, empty for non-stock profiles
    thickness: float
    density: float
    outline: tuple[Point, ...] = ()  # counter-clockwise polygon, or empty for a disc
    corners: float | tuple[float, ...] = 0.0  # fillet radius, one or per vertex
    disc: float = 0.0  # diameter, when the outline is a circle about (0, 0)
    holes: tuple[Hole, ...] = ()
    bends: tuple[tuple[Point, Point], ...] = ()  # bend lines of a flat pattern
    qty: int = 1
    note: str = ""
    part_of: str = ""  # a face of a bent part: cut and ordered as that flat pattern
    # For tangent arcs with explicit endpoints, one centre per outgoing edge
    # (None for a line). Include the extremes in outline for the sheet bounds.
    arc_centres: tuple[Point | None, ...] = ()

    windows: tuple["Sheet", ...] = ()  # interior profiles in the same frame

    def radius(self, i: int) -> float:
        c = self.corners
        return c[i] if isinstance(c, tuple) else c

    @property
    def area(self) -> float:
        area, _, _ = self._moments()
        if self.corners:
            for i in range(len(self.outline)):
                turn, d, r = _corner(self.outline, i, self.radius(i))
                if r:  # the sliver between the sharp corner and its fillet
                    area -= r * d - r * r * turn / 2
        return area

    @property
    def mass(self) -> float:
        return self.area * self.thickness * self.density

    @property
    def centroid(self) -> Point:
        area, mx, my = self._moments()
        return mx / area, my / area

    def _moments(self) -> tuple[float, float, float]:
        """Area and first moments including arc edges and holes, before corner fillets."""
        area = mx = my = 0.0
        if self.disc:
            area = math.pi * (self.disc / 2) ** 2
        else:
            pts = self.outline
            for p, q in zip(pts, pts[1:] + pts[:1]):
                a = _cross(p, q) / 2
                area += a
                mx += a * (p[0] + q[0]) / 3
                my += a * (p[1] + q[1]) / 3
            for i, c in enumerate(self.arc_centres):
                if c is None:
                    continue
                # Signed circular segment between the chord and the arc.
                r, start, sweep = _arc(c, pts[i], pts[(i + 1) % len(pts)])
                a = r**2 * (sweep - math.sin(sweep)) / 2
                moment = 2 / 3 * (r * math.sin(sweep / 2)) ** 3
                area += a
                mx += a * c[0] + moment * math.cos(start + sweep / 2)
                my += a * c[1] + moment * math.sin(start + sweep / 2)
        if area < 0:  # some profiles are wound clockwise
            area, mx, my = -area, -mx, -my
        for h in self.holes:
            a = math.pi * (h.diameter / 2) ** 2
            area -= a
            mx -= a * h.at[0]
            my -= a * h.at[1]
        for window in self.windows:
            a = window.area
            x, y = window.centroid
            area -= a
            mx -= a * x
            my -= a * y
        return area, mx, my

    @property
    def bounds(self) -> tuple[Point, Point]:
        if self.disc:
            r = self.disc / 2
            return (-r, -r), (r, r)
        xs = [p[0] for p in self.outline]
        ys = [p[1] for p in self.outline]
        return (min(xs), min(ys)), (max(xs), max(ys))

    def segments(self) -> list[tuple]:
        """The outline as ("line", p0, p1) and ("arc", centre, r, a0, a1, mid),
        angles in radians counter-clockwise from a0 to a1; a disc is one
        ("circle", centre, r)."""
        if self.disc:
            return [("circle", (0.0, 0.0), self.disc / 2)]
        pts, n = self.outline, len(self.outline)
        ends: list[tuple[Point, Point, tuple | None]] = []
        for i in range(n):
            turn, d, r = _corner(pts, i, self.radius(i))
            v = pts[i]
            if not r:
                ends.append((v, v, None))
                continue
            a, b = _unit(pts[i - 1], v), _unit(pts[(i + 1) % n], v)
            t1 = (v[0] + a[0] * d, v[1] + a[1] * d)
            t2 = (v[0] + b[0] * d, v[1] + b[1] * d)
            bis = _unit((a[0] + b[0], a[1] + b[1]), (0.0, 0.0))  # into the corner
            half = (math.pi - turn) / 2  # half the interior angle
            c = (v[0] + bis[0] * r / math.sin(half), v[1] + bis[1] * r / math.sin(half))
            mid = (c[0] - bis[0] * r, c[1] - bis[1] * r)
            a1, a2 = (
                math.atan2(t1[1] - c[1], t1[0] - c[0]),
                math.atan2(t2[1] - c[1], t2[0] - c[0]),
            )
            ccw = _cross(a, b) < 0  # the polygon turns left here
            arc = ("arc", c, r, *((a1, a2) if ccw else (a2, a1)), mid)
            ends.append((t1, t2, arc))
        out: list[tuple] = []
        for i in range(n):
            _, leave, arc = ends[i]
            arrive, _, _ = ends[(i + 1) % n]
            if arc and out and (joined := _join(out[-1], arc)):
                out[-1] = joined  # the next piece of the same arc
            elif arc:
                out.append(arc)
            centre = self.arc_centres[i] if self.arc_centres else None
            if centre is not None:
                r, start, sweep = _arc(centre, leave, arrive)
                half = start + sweep / 2
                mid = (centre[0] + r * math.cos(half), centre[1] + r * math.sin(half))
                end = start + sweep
                if sweep < 0:
                    start, end = end, start
                out.append(("arc", centre, r, start, end, mid))
            elif math.dist(leave, arrive) > 1e-9:
                out.append(("line", leave, arrive))
        return out


@dataclass(frozen=True)
class Placed:
    """A sheet in a link's frame: on "XZ" (+y), "YZ" (+x) or "XY" (+z)
    with its lower face at `offset` along the normal, its (0, 0) at `origin`
    in the plane's (u, v), `mirror` flipping u (the same part turned over)."""

    sheet: Sheet
    plane: str
    offset: float
    origin: Point = (0.0, 0.0)
    mirror: bool = False
    mirror_v: bool = False

    def to_plane(self, p: Point) -> Point:
        u = -p[0] if self.mirror else p[0]
        v = -p[1] if self.mirror_v else p[1]
        return (self.origin[0] + u, self.origin[1] + v)

    def to_link(self, p: Point) -> tuple[float, float, float]:
        u, v = self.to_plane(p)
        mid = self.offset + self.sheet.thickness / 2
        if self.plane == "YZ":
            return (mid, u, v)
        return (u, mid, v) if self.plane == "XZ" else (u, v, mid)

    @property
    def centre(self) -> tuple[float, float, float]:
        lo, hi = self.sheet.bounds
        return self.to_link(((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2))

    @property
    def size(self) -> tuple[float, float, float]:
        lo, hi = self.sheet.bounds
        du, dv, t = hi[0] - lo[0], hi[1] - lo[1], self.sheet.thickness
        if self.plane == "YZ":
            return (t, du, dv)
        return (du, t, dv) if self.plane == "XZ" else (du, dv, t)


def _unit(frm: Point, to: Point) -> Point:
    d = math.dist(frm, to)
    return ((frm[0] - to[0]) / d, (frm[1] - to[1]) / d)


def _cross(a: Point, b: Point) -> float:
    return a[0] * b[1] - a[1] * b[0]


def _arc(c: Point, p: Point, q: Point) -> tuple[float, float, float]:
    """Radius, start angle and signed sweep of the minor arc from p to q."""
    radius = math.dist(c, p)
    if not math.isclose(radius, math.dist(c, q)):
        raise ValueError("arc endpoints must lie on the same circle")
    start = math.atan2(p[1] - c[1], p[0] - c[0])
    end = math.atan2(q[1] - c[1], q[0] - c[0])
    return radius, start, math.remainder(end - start, math.tau)


def _join(a: tuple, b: tuple) -> tuple | None:
    """Two arcs that meet on one circle as one arc short of a full turn, else
    None."""
    if a[0] != "arc" or math.dist(a[1], b[1]) > 1e-9 or abs(a[2] - b[2]) > 1e-9:
        return None
    c, r = a[1], a[2]
    if abs(math.remainder(a[4] - b[3], math.tau)) < 1e-9:
        a0, a1 = a[3], b[4]
    elif abs(math.remainder(b[4] - a[3], math.tau)) < 1e-9:  # a clockwise outline
        a0, a1 = b[3], a[4]
    else:
        return None
    sweep = (a[4] - a[3]) % math.tau + (b[4] - b[3]) % math.tau
    if sweep > math.tau - 1e-6:
        return None
    m = a0 + sweep / 2
    return ("arc", c, r, a0, a1, (c[0] + r * math.cos(m), c[1] + r * math.sin(m)))


def _corner(pts: tuple[Point, ...], i: int, r: float) -> tuple[float, float, float]:
    """Turning angle, tangent distance and the usable radius at vertex i."""
    n = len(pts)
    v, a, b = pts[i], _unit(pts[i - 1], pts[i]), _unit(pts[(i + 1) % n], pts[i])
    cos = max(-1.0, min(1.0, a[0] * b[0] + a[1] * b[1]))
    interior = math.acos(cos)
    turn = math.pi - interior
    if not r or turn < 1e-6:
        return turn, 0.0, 0.0
    d = r / math.tan(interior / 2)
    room = min(math.dist(v, pts[i - 1]), math.dist(v, pts[(i + 1) % n])) / 2
    if d > room + 1e-9:  # too tight for the radius: shrink it to fit
        d = room
        r = d * math.tan(interior / 2)
    return turn, d, r


LAYERS = {
    "outline": "OUTLINE",
    "clearance": "CUT",
    "plain": "CUT",
    "tap": "TAP",
    "seat": "REAM",
    "bend": "BEND",
}


def dxf(sheet: Sheet) -> str:
    """The part as an R12 DXF in millimetres: outline, holes by kind on their
    own layers (tapped holes at the tap drill, seats under size), bend lines."""
    mm = 1000.0
    lines: list[str] = []

    def add(*pairs: tuple[int, object]) -> None:
        for code, value in pairs:
            lines.append(str(code))
            lines.append(f"{value:.4f}" if isinstance(value, float) else str(value))

    add((0, "SECTION"), (2, "HEADER"), (9, "$INSUNITS"), (70, 4), (0, "ENDSEC"))
    add((0, "SECTION"), (2, "TABLES"), (0, "TABLE"), (2, "LAYER"), (70, len(LAYERS)))
    for i, layer in enumerate(sorted(set(LAYERS.values()))):
        add((0, "LAYER"), (2, layer), (70, 0), (62, i + 1), (6, "CONTINUOUS"))
    add((0, "ENDTAB"), (0, "ENDSEC"), (0, "SECTION"), (2, "ENTITIES"))
    for seg in (s for profile in (sheet, *sheet.windows) for s in profile.segments()):
        if seg[0] == "line":
            _, p0, p1 = seg
            add((0, "LINE"), (8, LAYERS["outline"]))
            add((10, p0[0] * mm), (20, p0[1] * mm), (30, 0.0))
            add((11, p1[0] * mm), (21, p1[1] * mm), (31, 0.0))
        elif seg[0] == "arc":
            _, c, r, a0, a1, _ = seg
            add((0, "ARC"), (8, LAYERS["outline"]))
            add((10, c[0] * mm), (20, c[1] * mm), (30, 0.0), (40, r * mm))
            add((50, math.degrees(a0) % 360), (51, math.degrees(a1) % 360))
        else:
            _, c, r = seg
            add((0, "CIRCLE"), (8, LAYERS["outline"]))
            add((10, c[0] * mm), (20, c[1] * mm), (30, 0.0), (40, r * mm))
    for hole in sheet.holes:
        add((0, "CIRCLE"), (8, LAYERS[hole.kind]))
        add((10, hole.at[0] * mm), (20, hole.at[1] * mm), (30, 0.0))
        add((40, (hole.pilot or hole.diameter) / 2 * mm))
    for p0, p1 in sheet.bends:
        add((0, "LINE"), (8, LAYERS["bend"]))
        add((10, p0[0] * mm), (20, p0[1] * mm), (30, 0.0))
        add((11, p1[0] * mm), (21, p1[1] * mm), (31, 0.0))
    add((0, "ENDSEC"), (0, "EOF"))
    return "\n".join(lines) + "\n"


def circle_holes(
    count: int,
    circle: float,
    diameter: float,
    kind: str = "clearance",
    note: str = "",
    at: Point = (0.0, 0.0),
    start: float = 0.0,
) -> tuple[Hole, ...]:
    """`count` holes evenly round a bolt circle of diameter `circle`."""
    r = circle / 2
    return tuple(
        Hole(
            (
                at[0] + r * math.cos(start + 2 * math.pi * i / count),
                at[1] + r * math.sin(start + 2 * math.pi * i / count),
            ),
            diameter,
            kind,
            note,
        )
        for i in range(count)
    )


def wrap(
    holes: tuple[Hole, ...],
    edge: float,
    step: float = math.radians(15),
    *,
    lands: tuple[tuple[Point, float], ...] = (),
) -> tuple[tuple[Point, ...], tuple[float, ...]]:
    """The outline of a rope pulled tight round the holes, and its corners.

    The rope runs round a pad about each hole: `edge` from its centre, or for
    a hole wider than `edge`, its own radius plus `edge / 2`, the wall the
    widest hole within the rule keeps. Holes inside the rope add nothing.
    Each pad's arc is split into pieces of at most `step`, one rounded vertex
    each, so `Sheet.segments` gives the pads exactly; a vertex stands at most
    1 / cos(step / 2) - 1 of its radius outside them (0.9 % at 15°)."""
    # Additional circular lands can widen an outline without changing a bore.
    pads = list(
        {(h.at, max(edge, h.diameter / 2 + edge / 2)) for h in holes}.union(lands)
    )
    pads = [
        (c, r)
        for c, r in pads
        if not any(
            math.dist(c, q) + r <= s + 1e-12 and (q, s) != (c, r) for q, s in pads
        )
    ]

    def rope(i: int, j: int) -> Point | None:
        """Outward normal of the tangent from pad i to pad j with every pad
        on its left, if there is one."""
        (ci, ri), (cj, rj) = pads[i], pads[j]
        dx, dy = cj[0] - ci[0], cj[1] - ci[1]
        d = math.hypot(dx, dy)
        if abs(ri - rj) >= d:
            return None
        a, b = (ri - rj) / d, math.sqrt(1 - ((ri - rj) / d) ** 2)
        n = ((a * dx + b * dy) / d, (a * dy - b * dx) / d)
        line = n[0] * ci[0] + n[1] * ci[1] + ri
        if any(n[0] * c[0] + n[1] * c[1] + r > line + 1e-12 for c, r in pads):
            return None
        return n

    def length(i: int, j: int) -> float:
        n = rope(i, j)
        assert n
        (ci, ri), (cj, rj) = pads[i], pads[j]
        return math.dist(
            (ci[0] + ri * n[0], ci[1] + ri * n[1]),
            (cj[0] + rj * n[0], cj[1] + rj * n[1]),
        )

    # Walk supporting tangents in order of their outward normals. A large
    # pad between smaller ones can appear on the perimeter more than once.
    # On a shared straight run keep only the longest tangent.
    runs: dict[Point, tuple[int, int]] = {}
    for i in range(len(pads)):
        for j in range(len(pads)):
            normal = rope(i, j)
            if normal is None:
                continue
            key = (round(normal[0], 12), round(normal[1], 12))
            if key not in runs or length(i, j) > length(*runs[key]):
                runs[key] = (i, j)
    order = sorted(runs, key=lambda n: math.atan2(n[1], n[0]) % math.tau)
    chain = [runs[n][0] for n in order] if runs else [0]

    outline: list[Point] = []
    corners: list[float] = []
    for k, i in enumerate(chain):
        c, r = pads[i]
        if len(chain) == 1:
            start, sweep, room = 0.0, math.tau, math.inf
        else:
            before, after = chain[k - 1], chain[(k + 1) % len(chain)]
            n0, n1 = rope(before, i), rope(i, after)
            assert n0 and n1
            start = math.atan2(n0[1], n0[0])
            sweep = (math.atan2(n1[1], n1[0]) - start) % math.tau
            room = min(length(before, i), length(i, after)) / 2
        # A piece's corner sits r·tan(piece / 2) along each tangent: keep it
        # within half the straight run, so no corner has to shrink to fit.
        piece = min(step, 2 * math.atan(max(room, 1e-4) / r))
        count = max(1, math.ceil(sweep / piece - 1e-9))
        piece = sweep / count
        for m in range(count):
            a = start + piece * (m + 0.5)
            far = r / math.cos(piece / 2)
            outline.append((c[0] + far * math.cos(a), c[1] + far * math.sin(a)))
            corners.append(r)
    return tuple(outline), tuple(corners)
