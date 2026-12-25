"""Nominal geometric screens. Check tools before the opposite drive goes in."""

from math import hypot

import numpy as np

from robot.arm import bench

from . import frame, links
from .assembly import route
from .layout import LINE, D, L, P, R, S, housing, pin


def check_tools(parts):
    tools = []

    def test(name, part, tool):
        volume = (part ^ tool).volume()
        if volume > 1e-4:
            raise ValueError(f"{name} blocked by {volume:.3f} mm³")
        tools.append(name)

    for x, y in housing():
        test("base rear", parts["base"], pin(x, y, -90, 4, 79))
        for z in (frame.LEFT - 60, frame.RIGHT + 11):
            test("turret rear", parts["turret"], pin(x, y, z, 4, 49))
    for x, y in bench.circle(6, 12.5):
        test(
            "lift head",
            parts["lift"],
            pin(x, y, P.lift_face + bench.SEAT + 0.01, 4, 110),
        )
        test(
            "pan head",
            parts["turret"],
            pin(x, y, bench.SEAT + 0.01, 4, 160)
            .rotate((-90, 0, 0))
            .translate((0, -P.height, frame.CENTER)),
        )
        test(
            "drive head",
            parts["pinion"],
            pin(x, y, -65, 4, 65 + P.drive_face - bench.SEAT - 0.01),
        )
    for name, start, z in (
        ("lift", P.seat, -P.offset - 29),
        ("support", -P.seat, -P.offset - 29),
        ("drum", P.fore_seat, P.offset + 29),
    ):
        for depth in (13, P.socket - 13):
            x = start + np.sign(start) * depth
            for side in (-1, 1):
                test(
                    name + " pinch",
                    parts[name],
                    pin(0, 0, 9.01, 5.5, 42)
                    .rotate((-90 * side, 0, 0))
                    .translate((x, 0, z)),
                )
    for z in (-59, -33):
        for side in (-1, 1):
            test(
                "shaft pinch",
                parts["support"],
                pin(0, 0, 9.01, 5.5, 42)
                .rotate((-90 * side, 0, 0))
                .translate((17, 0, z)),
            )
    rear = parts["bridge"].rotate((180, 0, 90)).translate((0, 0, -11))
    test("pan bridge", parts["base"], rear)
    return len(tools)


def sweep(d):
    # Conservative separation by axial slabs. Forearm socket and tube pass
    # over the cord even in the fully folded position. Ignore intentional
    # mating faces (drum/rim to its foot, support to shim and bearings).
    rows = []
    z_low = links.forearm().bounding_box()[2]
    for fold in range(181):
        q = (fold - 90) / 360
        line = route(d, q)
        # Distances to the shoulders from the entire forearm tube centreline.
        u = np.cos(np.radians(fold))
        t = np.clip(-D * u, P.fore_seat, P.fore_seat + L)
        near = hypot(D + t * u, t * np.sin(np.radians(fold)))
        rows.append(
            (
                fold,
                near - 54 - bench.BORE / 2,
                2 * P.offset - bench.BORE,
                min(z_low - line[:, 2].max(), line[:, 2].min() + P.rim + 2) - LINE / 2,
                P.offset - S - P.rim,
                D - P.fore_seat - L - R - bench.BORE / 2,
            )
        )
    low = np.min(rows, axis=0)[1:]
    if min(low) <= 0:
        raise ValueError(f"Interference {low}")
    return rows
