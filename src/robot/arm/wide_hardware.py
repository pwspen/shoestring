"""Space claims for the trial polished sleeves, flared liners and metal supports."""

import math

import numpy as np

from robot.arm import router, routing
from robot.arm.solid import Solid
from robot.arm.turned import Form, Section

X, Y, Z = np.eye(3)


def supports(arm, frames):
    t, w = arm.tripod, arm.wide_wrist
    pivot = arm.links["forearm"].length
    cap = pivot - t.fan - t.guide + t.flange
    half, inner, outer = w.bar_span
    tube = t.cord_bend - arm.tendon.line / 2
    density = arm.materials["aluminium"].density
    sets = ((w.top, -half, half), (w.lower, inner, outer), (w.lower, -outer, -inner))
    for i, ((throat, x, z), lo, hi) in enumerate(sets):
        x += pivot
        yield from router.station_bolts(arm, (cap - t.flange) * X, i, frames[i][2])
        yield Solid(
            f"wrist_bar{i}",
            "tube",
            (tube, tube - w.shell, hi - lo),
            (x, (lo + hi) / 2, z),
            "y",
            "aluminium",
            density,
        )
        # A hard, smooth radiused mouth. The bare line has radial running
        # clearance, so its nominal tangent is slightly inside the wall.
        r = t.cord_bend - arm.tendon.line / 2
        bore = t.line_bore / 2
        angle = math.radians(w.flare)
        deep = r * math.sin(angle)
        lip = bore + r * (1 - math.cos(angle))
        neck = bore + w.shell
        rear = throat + pivot - t.web
        start = throat + pivot
        at = np.array([start, *routing.outlets(arm)[i]])
        profile = (
            (bore, rear - start),
            (bore, 0),
            (lip, deep),
            (lip + w.shell, deep),
            (lip + w.shell, 0),
            (neck, 0),
            (neck, rear - start),
        )
        liner = Section("new", at, Y, X, profile, arcs=((1, (bore + r, 0), -angle),))
        yield Form(
            f"wrist_flare{i}",
            "box",
            (start + deep - cap, 2 * (lip + w.shell), 2 * (lip + w.shell)),
            tuple(at),
            "x",
            "aluminium",
            density,
            sections=(liner,),
        )
        # Bridge the existing cap lands to the transverse ends. Square
        # corners bound the keep-out only. Form radii and retention TBD.
        for sign in (1, -1) if i == 0 else ((1,) if i == 1 else (-1,)):
            edge = (half if i == 0 else outer) * sign
            wall = t.web
            side = min(edge, edge - sign * wall)
            land = min(frames[i][2], key=lambda hole: abs(hole.at[0] - edge))
            y0, z0 = land.at
            pad = t.brace_pad
            tip = tube + wall
            start_cut, end_cut, level = w.relief
            relief = (
                () if i == 0 else ((level, pivot + end_cut), (level, pivot + start_cut))
            )
            plate = Section(
                "new",
                (0, side, 0),
                Z,
                X,
                ((z0 - pad, cap), (z0 + pad, cap), (z + tip, x), (z - tip, x), *relief),
                wall,
                arcs=((2, (z, x), math.pi),),
            )
            foot = router.rectangle(
                (cap, 0, 0),
                Y,
                Z,
                min(y0 - pad, side),
                max(y0 + pad, side + wall),
                z0 - pad,
                z0 + pad,
                wall,
            )
            slot = router.cylinder(
                "cut", (x, side, z), Z, Y, tube + t.running, -wall, wall * 2
            )
            bolt = router.cylinder(
                "cut", (cap, y0, z0), Y, X, land.diameter / 2, -wall, wall * 2
            )
            yield Form(
                f"wrist_bracket{i}_{sign}",
                "box",
                (x + tip - cap, wall, 2 * tip),
                ((x + cap) / 2, side + wall / 2, (z + z0) / 2),
                "y",
                "aluminium",
                density,
                sections=(plate, foot, slot, bolt),
            )
        if i:
            spare = min(frames[i][2], key=lambda h: abs(h.at[0]))
            hole = spare.at
            yield Solid(
                f"wrist_washer{i}",
                "tube",
                (pad, spare.diameter / 2, wall),
                (cap + wall / 2, *hole),
                "x",
                "aluminium",
                density,
            )
        # Flare lands on the front of a transverse strap spanning the
        # cheeks (top) or cantilevered in from the side arm (lower pair).
        strap_y = 0 if i == 0 else math.copysign(outer - wall, lo)
        pad = neck + wall
        l, h = (
            (-half + wall, half - wall)
            if i == 0
            else (min(strap_y, at[1] - pad), max(strap_y, at[1] + pad))
        )
        top = (
            (max(t.brace_radius, at[2] + pad) if arm.split.enabled else t.brace_radius)
            if i == 0
            else at[2] + pad
        )
        strap = Section(
            "new",
            (rear, 0, 0),
            Y,
            Z,
            ((l, at[2] - pad), (h, at[2] - pad), (h, top), (l, top)),
            wall,
        )
        cut = router.cylinder("cut", at, Y, X, neck + t.running, -2 * wall, wall)
        yield Form(
            f"wrist_bridge{i}",
            "box",
            (wall, h - l, 2 * pad),
            (rear + wall / 2, (l + h) / 2, at[2]),
            "x",
            "aluminium",
            density,
            sections=(strap, cut),
        )
