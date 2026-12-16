"""Full-stroke bounds for one wedge and its rotated neighbour, in mm."""

import math
from dataclasses import dataclass, field, replace
from functools import lru_cache

import numpy as np
from manifold3d import Manifold as M

from robot.arm import catalog
from robot.arm.bank.bodies import spin
from robot.arm.bank.layout import Layout
from robot.arm.bank.pocket import SLEEVE, blanks, holes
from robot.arm.spec import Arm, Bank, SpecError

SLEEVE_R = 7
FORK_HALF_DEPTH = 4
FORK_HALF_WIDTH = 6.5
RING = 4
BOARD = 1.6
PAD = 2


def box(x, y, z, dx, dy, dz):
    return M.cube((dx, dy, dz)).translate((x, y, z))


def pin(x, y, z, r, h):
    return M.cylinder(h, r, quality=48).translate((x, y, z))


def limits(l):
    """Sliding solids extruded through the whole stroke, including both extremes of payout."""
    u, v, span = l.u, l.v, l.stroke
    base = l.slider(span)
    length, width, height = l.body
    radius = l.bank.pitch_range[1] * 500
    drift = radius - l.axis_v + 0.1
    drum = (
        pin(0, 0, -l.width / 2, radius + PAD, l.width)
        .rotate((0, 90, 0))
        .translate((0, l.axis_v, l.drum(span)))
    )
    blocks = blanks(l, base)
    (_, top, _), (_, thickness, _) = blocks["keeper"]
    diameter, head_height = catalog.load().bolts["m3"].head
    r = diameter * 500
    heads = {
        name + " head": box(
            x - r, top + thickness, z - r, 2 * r, head_height * 1000, span + 2 * r
        )
        for name, x, z in holes(blocks)
    }
    shapes = {
        **heads,
        "drum": M.batch_hull([drum, drum.translate((0, 0, span))]),
        "motor": box(
            l.face,
            v + 10,
            base + l.bank.motor_setback * 1000,
            height,
            width,
            length + span,
        ),
        "spring": pin(u, v, l.seat, l.spring.outer * 500, l.relaxed),
        "shoe": pin(u, v, base, SLEEVE_R, SLEEVE + span),
        **{name: box(*p, w, h, d + span) for name, (p, (w, h, d)) in blocks.items()},
        "rail": pin(
            u,
            v,
            l.rail_ends[0],
            l.rail_diameter / 2,
            l.rail_ends[1] - l.rail_ends[0],
        ),
        "line": box(
            -l.max_walk / 2 - l.line / 2,
            -l.line / 2 - drift,
            l.tangent - 2,
            l.max_walk + l.line,
            l.line + 2 * drift,
            l.drum(0) - l.tangent + 4,
        ),
    }

    if not l.parallel:
        shapes.update(
            {
                "stalk": pin(
                    l.stalk,
                    v,
                    base + SLEEVE - 5,
                    5,
                    l.magnet(0) + l.bank.magnet[1] * 500 - base - SLEEVE + 5,
                ),
                "arm": box(
                    l.stalk, v - 2.5, base + SLEEVE - 5, u - l.stalk, 5, 5 + span
                ),
                "wire": pin(
                    *l.wire,
                    base - 5,
                    l.bank.wire_diameter * 500,
                    l.along(l.wire[0], l.bank.pcb * 1000) - base + 5,
                ),
            }
        )
    else:
        bottom = l.magnet(span) - l.bank.magnet[1] * 500
        lead = l.along(l.wire[0], l.bank.pcb * 1000 - BOARD)
        shapes.update(
            {
                "stalk": pin(l.stalk, v, bottom, 5, l.slider(0) - 3 - bottom),
                **{
                    name: box(*p, w, h, d + span)
                    for name, (p, (w, h, d)) in l.post_arm(base).items()
                },
                "wire": pin(
                    *l.wire, lead, l.bank.wire_diameter * 500, l.slider(0) + 6 - lead
                ),
                "post guide": pin(l.stalk, v, -l.station, 8, 24),
                "rail cap": pin(
                    u,
                    v,
                    l.slider(0) + SLEEVE,
                    7,
                    l.bank.rear_plate * 1000 - l.station - l.slider(0) - SLEEVE + 3.5,
                ),
            }
        )
        # Bound both tangent endpoints, then the entire free span by convexity.
        # For an external tangent the angle increases with decreasing drum
        # radius and shorter span. Include the line radius on all faces.
        small = replace(l, pitch=l.bank.pitch_range[0])
        a = small.contacts(span, 0)[2]
        if not 0 < l.contacts(0, 0)[2] <= a < math.pi / 2:
            raise SpecError("straight rails need an inward takeoff")
        r = l.line / 2
        w = l.max_walk / 2 + r
        shapes["line"] = M.batch_hull(
            [
                box(
                    -r,
                    l.exit - l.origin - r,
                    -r,
                    2 * r,
                    l.idler * (1 - math.cos(a)) + 2 * r,
                    l.idler * math.sin(a) + 2 * r,
                ),
                box(
                    -w,
                    l.axis_v - radius - r,
                    l.drum(span) - r,
                    2 * w,
                    radius - small.radius * math.cos(a) + 2 * r,
                    span + radius * math.sin(a) + 2 * r,
                ),
            ]
        )
    return shapes


def radial(m):
    return float(np.linalg.norm(m.to_mesh().vert_properties[:, :2], axis=1).max())


def gaps(l: Layout, roll=0, local=None):
    if local is None:
        local = limits(l)
    u, v, _ = spin((l.u, l.v, 0), roll)
    # Roll about the incoming line with both rail seats on their original planes.
    shift = (u - l.u) * l.s / l.c
    shapes = {
        k: l.place(m.rotate((0, 0, roll)).translate((0, 0, shift)))
        for k, m in local.items()
    }
    if roll:
        # Necessary conditions only. The magnet arm and routing would change.
        for key in ("stalk", "arm", "wire", "line"):
            del shapes[key]
    # Full-stroke hulls may overlap between parts on the SAME carriage at
    # different times. Only test separate channels or disjoint paths here.
    adjacent = {k: m.rotate((0, 0, l.step)) for k, m in shapes.items()}
    dist, i, j = min(
        (m.min_gap(n, 10), i, j) for i, m in shapes.items() for j, n in adjacent.items()
    )
    b = l.bank
    sr = l.stalk
    wire = local["wire"]
    mag = local["stalk"]
    ring_z = b.rear_plate * 1000
    axis = l.point(u, v, l.along(u, ring_z + RING))
    inner = l.point(u, v, l.along(u, ring_z))
    margins = {
        f"neighbours {i}/{j}": dist,
        "swept radius reserve": l.envelope_radius - max(map(radial, shapes.values())),
        "support above keeper": ring_z - shapes["keeper"].bounding_box()[5],
        "support above motor": ring_z - shapes["motor"].bounding_box()[5],
    }
    if l.parallel:
        margins.update(
            {
                "board below drum": shapes["drum"].bounding_box()[2]
                - b.pcb * 1000
                - BOARD / 2,
                "gauge pilot edge": l.retainer_radius - l.rail_radius - 5.2,
                "post guide to arm": shapes["post arm"].bounding_box()[2]
                - shapes["post guide"].bounding_box()[5],
                "guide to wire": local["post guide"].min_gap(wire, 10),
            }
        )
    else:
        margins.update(
            {
                "board above drum": b.pcb * 1000
                - BOARD / 2
                - shapes["drum"].bounding_box()[5],
                "rail socket edge": l.retainer_radius
                - math.hypot(*axis[:2])
                - l.rail_diameter / (2 * l.c),
                "retainer inner edge": math.hypot(*inner[:2])
                - 58
                - l.rail_diameter / (2 * l.c),
            }
        )
    if roll:
        return margins
    top = max(p.bounding_box()[5] for p in shapes.values())
    return margins | {
        "axial reserve": b.length * 1000 + l.front_limit - top,
        "wire corridor": min(
            wire.min_gap(local[key], 10)
            for key in [
                "motor",
                *(l.post_arm(0) if l.parallel else ("arm",)),
                "stalk",
                "shoe",
                *blanks(l, l.slider(0)),
                "drum",
                "spring",
            ]
        ),
        "line corridor": min(
            local["line"].min_gap(local[key], 10)
            for key in ["motor", "stalk", "spring", "wire"]
        ),
        "post to drum": mag.min_gap(local["drum"], 10),
        "post to sleeve": abs(l.u - sr) - 5 - SLEEVE_R,
    }


@dataclass
class Trial:
    layout: Layout
    margins: dict[str, float]
    roll: int

    @property
    def gap(self):
        return min(self.margins.values())

    @property
    def worst(self):
        return min(self.margins, key=self.margins.get)


@dataclass(frozen=True)
class Packing:
    """Only the common bank, rail and line dimensions affect station spacing."""

    bank: Bank
    rail: float
    line: float
    arm: Arm = field(compare=False)


@lru_cache(maxsize=8)
def _margins(key: Packing):
    lo, hi = key.bank.tilt
    results = []
    for a in np.arange(lo, hi + 0.01, 0.5)[::-1]:
        for forward in (True, False):
            l = Layout(key.arm, float(a), forward, key.bank.pitch_range[1])
            local = limits(l)
            for roll in (0, 90, -90):
                results.append((l.angle, forward, roll, gaps(l, roll, local)))
    return results


def solve(arm: Arm):
    """Size the common ring independently of the installed mix."""
    b = arm.bank
    if b.nose_margin < 0 or b.radial_reserve < 0:
        raise SpecError("negative plate margin or radial reserve")
    small, large = b.pitch_range
    if b.count < 3:
        raise SpecError("provide at least three drum diameters for a ring")
    for i, d in enumerate(b.pitches, 1):
        if not small <= d <= large:
            raise SpecError(
                f"station {i}: {1000 * d:g} mm outside {1000 * small:g}–{1000 * large:g} mm pitch range"
            )
    if (
        2
        * (b.exit_radius * 1000 + b.idler * 500 - FORK_HALF_DEPTH)
        * math.tan(math.pi / b.count)
        < 2 * FORK_HALF_WIDTH + 1
    ):
        raise SpecError(f"{b.count} stations leave less than 1 mm between idler forks")
    if b.count in b.parallel_counts:
        from robot.arm.bank import parallel

        return parallel.solve(arm)
    lo, hi = b.tilt
    if not 0 < lo <= hi < 60:
        raise SpecError("invalid tilt search")
    key = Packing(
        replace(b, pitches=(large,) * b.count), arm.drive.rod[0], arm.tendon.line, arm
    )
    trials = [
        Trial(Layout(arm, a, forward, large), dict(margins), roll)
        for a, forward, roll, margins in _margins(key)
    ]
    radial_trials = [t for t in trials if not t.roll]
    passing = [t for t in radial_trials if t.gap >= 1]
    if passing:
        # With the same ring diameter use the longer lead to reduce fleet.
        best = min(passing, key=lambda t: (t.layout.angle, t.layout.forward))
        l = best.layout
        # Keep the board screw pads and an edge land even on small rings.
        radius = max(
            81, math.ceil(b.diameter * 500 - best.margins["swept radius reserve"] + 1)
        )
        if radius < b.diameter * 500:
            bank = replace(b, diameter=radius / 500)
            l = replace(l, arm=replace(arm, bank=bank))
            best = Trial(l, gaps(l), 0)
        return best, trials
    best = max(radial_trials, key=lambda trial: trial.gap)
    raise SpecError(
        f"{b.count} stations cannot maintain 1 mm clearance. Best {best.layout.angle} deg, {best.worst}: {best.gap:.2f} mm"
    )
