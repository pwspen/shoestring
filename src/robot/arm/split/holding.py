"""Straight-wrist static drive loads on the split arm's mechanical angle grid."""

from pathlib import Path

import numpy as np

from robot.arm import balance, metrics, parts, spec
from robot.arm.split import check
from robot.arm.workspace import Grid, GridMask
from robot.arm.workspace_maps import COST, Scale, tiles


def grid(arm):
    """Include cushioned travel, excluding the absolute forearm stop."""

    def samples(low, high):
        # Preserve the fractional stop and keep the interior on whole degrees.
        return np.unique(np.r_[low, np.arange(np.ceil(low), high), high])

    lift, fold = np.meshgrid(*(samples(*j.range) for j in arm.joints[1:3]))
    return lift, fold, lift - fold >= arm.drive.crank_min


def loads(arm, lift, fold, kg):
    """Superpose upper and distal first moments at 0° and 90°."""
    horizontal, vertical = [check.measures(arm, t, 0) for t in (0, 90)]

    def moments(sample):
        empty, loaded = sample["joint_hold"]
        shoulder, elbow = (empty + kg * (loaded - empty))[:2]
        return shoulder + elbow, -elbow

    x, z = map(moments, (horizontal, vertical))
    angles = np.radians(np.stack((lift, lift - fold), axis=-1))
    demand = x * np.cos(angles) + z * np.sin(angles)
    demand[..., 0] += 0.5 * demand[..., 1]
    effort = demand - metrics.assistance(balance.slides(arm), lift, fold)[..., 1:3]
    a, b = horizontal["pinch"][:2]
    fore = (b[0] + 1j * b[2]) * np.exp(-1j * np.radians(fold))
    reach = np.abs(a[0] - b[0] + fore)
    return effort, reach


def horizontal_limits(arm):
    """Continuous drive limits in kg at a straight horizontal pinch."""
    empty, loaded = (loads(arm, 0, 0, kg)[0] for kg in (0, 1))
    rated = np.array([parts.torque_limits(arm, j)[0] for j in arm.joints[1:3]])
    slope = loaded - empty
    return (rated - np.sign(slope) * empty) / np.abs(slope)


def chart(arm):
    lift, fold, valid = grid(arm)
    rows, cols = lift.shape
    mask = GridMask(Grid(cols, rows), valid, valid)
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1320" height="1090" viewBox="0 0 1320 1090" font-family="Liberation Sans,Arial,sans-serif" fill="#162f45"><rect width="100%" height="100%" fill="#fafbfc"/>'
    ]

    def text(x, y, label, size=16, anchor="middle", weight=400):
        svg.append(
            f'<text x="{x}" y="{y}" text-anchor="{anchor}" font-size="{size}" font-weight="{weight}">{label}</text>'
        )

    text(44, 43, "Split arm   /   Static holding torque", 30, "start", 700)
    text(
        44,
        73,
        "Fixed springs   •   Straight wrist, closed pinch   •   1° grid   •   Grey exceeds the absolute forearm stop",
        18,
        "start",
    )
    signed = (
        "#164872",
        "#286a98",
        "#5396b6",
        "#8bc1d0",
        "#cce3e5",
        "#f3f0e9",
        "#f8ddbd",
        "#f5af73",
        "#e37549",
        "#bc402d",
        "#841d37",
    )
    payloads = (0, arm.split.counterweight.bias[0])
    cases = [loads(arm, lift, fold, kg) for kg in payloads]
    for col, title in enumerate(
        ("Total  |lift| + |elbow|", "Lift drive", "Elbow drive")
    ):
        left = 125 + col * 398
        text(left + 169, 114, title, 21, weight=700)
        scale = (
            Scale(tuple(np.arange(0.6, 6.1, 0.6)), "N·m", COST)
            if not col
            else Scale(tuple(np.arange(-9, 10, 2) * 0.4), "N·m", signed)
        )
        for i, color in enumerate(scale.colors):
            svg.append(
                f'<rect x="{left + 30 * i}" y="128" width="30" height="14" fill="{color}"/>'
            )
        for i, t in enumerate(scale.edges, 1):
            text(left + 30 * i, 159, f"{t:g}", 13)
        for row, (effort, reach) in enumerate(cases):
            top = 205 + row * 416
            if not col:
                label = f"{payloads[row] * 1000:.0f} g" if row else "Empty"
                text(36, top + 178, label, 16, weight=700)
            values = effort[..., col - 1] if col else abs(effort).sum(axis=-1)
            peak = np.max(abs(values[valid]))
            text(
                left + 165, top - 11, f"Peak magnitude   {peak:.2f} N·m", 16, weight=600
            )
            svg.append(
                f'<g transform="translate({left} {top}) scale({330 / cols} {345 / rows})" shape-rendering="crispEdges">{tiles(mask, values[valid], scale)}</g>'
            )

            def y(t, top=top):
                return top + (fold[-1, 0] - t + 0.5) * 345 / rows

            for t in range(0, 181, 30):
                text(left - 9, y(t) + 5, f"{t}°", 14, "end")
            for t in (-29, 0, 30, 60, 90, 108):
                text(left + (t - lift[0, 0] + 0.5) * 330 / cols, top + 366, f"{t}°", 14)
            for radius in (0.4, 0.6, 0.8, 1.0):
                if radius > reach.max():
                    continue
                j = np.argmin(abs(reach[:, 0] - radius))
                line = y(fold[j, 0])
                start = left + np.argmax(valid[j]) * 330 / cols
                svg.append(
                    f'<path d="M{start} {line}H{left + 330}" stroke="#162f45" stroke-opacity=".7" stroke-dasharray="5 4"/><rect x="{left + 291}" y="{line - 9}" width="39" height="17" rx="3" fill="#fff" opacity=".88"/>'
                )
                text(left + 311, line + 4, f"{radius:.1f} m", 12)
    text(
        660,
        1023,
        "Shoulder lift →     /     Elbow fold ↑     /     Dashed lines show shoulder-to-pinch distance",
        18,
        weight=600,
    )
    text(
        660,
        1059,
        "Drive output N·m   •   Positive raises the link   •   Colours saturate at the end bins   •   Gravity only, no contact or stop forces",
        16,
    )
    return "".join(svg) + "</svg>\n"


if __name__ == "__main__":
    Path("hardware/split-holding.svg").write_text(chart(spec.load(split=True)))
