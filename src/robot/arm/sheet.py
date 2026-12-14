"""Flat parts cut from sheet: an outline with rounded corners and holes, in the
part's own plane, in metres. One `Sheet` is one SendCutSend part; `Placed` puts
it in a link's frame for the assembly. `dxf` writes the cut file, `segments`
gives the outline as lines and arcs for any drawer.

Hole kinds: `clearance` (a bolt passes), `tap` (cut at the tap drill, tapped by
the cutter), `seat` (cut under size, reamed to a bearing's outer), `plain`.
"""

import math
from dataclasses import dataclass

Point = tuple[float, float]


@dataclass(frozen=True)
class Hole:
    at: Point
    diameter: float  # as cut
    kind: str = "clearance"
    note: str = ""


@dataclass(frozen=True)
class Sheet:
    name: str
    stock: str  # a key of the catalog's sheets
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

    def radius(self, i: int) -> float:
        c = self.corners
        return c[i] if isinstance(c, tuple) else c

    @property
    def area(self) -> float:
        if self.disc:
            area = math.pi * self.disc**2 / 4
        else:
            pts = self.outline
            area = (
                abs(
                    sum(
                        pts[i][0] * pts[(i + 1) % len(pts)][1]
                        - pts[(i + 1) % len(pts)][0] * pts[i][1]
                        for i in range(len(pts))
                    )
                )
                / 2
            )
            for i in range(len(pts)):
                turn, d, r = _corner(pts, i, self.radius(i))
                if r:  # the sliver between the sharp corner and its fillet
                    area -= r * d - r * r * turn / 2
        return area - sum(math.pi * h.diameter**2 / 4 for h in self.holes)

    @property
    def mass(self) -> float:
        return self.area * self.thickness * self.density

    @property
    def centroid(self) -> Point:
        """First moments of the polygon and holes, neglecting corner fillets."""
        area = mx = my = 0.0
        if self.disc:
            area = math.pi * (self.disc / 2) ** 2
        else:
            for p, q in zip(self.outline, self.outline[1:] + self.outline[:1]):
                a = _cross(p, q) / 2
                area += a
                mx += a * (p[0] + q[0]) / 3
                my += a * (p[1] + q[1]) / 3
        if area < 0:  # some profiles are wound clockwise
            area, mx, my = -area, -mx, -my
        for h in self.holes:
            a = math.pi * (h.diameter / 2) ** 2
            area -= a
            mx -= a * h.at[0]
            my -= a * h.at[1]
        return mx / area, my / area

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
            if arc:
                out.append(arc)
            if math.dist(leave, arrive) > 1e-9:
                out.append(("line", leave, arrive))
        return out


@dataclass(frozen=True)
class Placed:
    """A sheet in a link's frame: on plane "XZ" (normal +y) or "XY" (normal +z)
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
        return (u, mid, v) if self.plane == "XZ" else (u, v, mid)

    @property
    def centre(self) -> tuple[float, float, float]:
        lo, hi = self.sheet.bounds
        return self.to_link(((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2))

    @property
    def size(self) -> tuple[float, float, float]:
        lo, hi = self.sheet.bounds
        du, dv, t = hi[0] - lo[0], hi[1] - lo[1], self.sheet.thickness
        return (du, t, dv) if self.plane == "XZ" else (du, dv, t)


def _unit(frm: Point, to: Point) -> Point:
    d = math.dist(frm, to)
    return ((frm[0] - to[0]) / d, (frm[1] - to[1]) / d)


def _cross(a: Point, b: Point) -> float:
    return a[0] * b[1] - a[1] * b[0]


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
    for seg in sheet.segments():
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
        add((40, hole.diameter / 2 * mm))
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
