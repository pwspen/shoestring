"""Portable SVG heatmaps for the arm benchmark. No plotting runtime or fonts required."""

from collections.abc import Iterable
from dataclasses import dataclass
from html import escape

import numpy as np

from robot.arm.workspace import GridMask, Study

# Low to high. A separate warm ramp distinguishes cost from available capacity.
CAPACITY = (
    "#302357",
    "#40347c",
    "#414b92",
    "#35639e",
    "#267ca5",
    "#148f9d",
    "#0b9e8a",
    "#38b574",
    "#76ca62",
    "#bbdb55",
    "#ffdf58",
)
COST = (
    "#204964",
    "#2c627c",
    "#3c7e8f",
    "#589c98",
    "#8bb695",
    "#bac88a",
    "#e4cf7e",
    "#f4b75e",
    "#ed8542",
    "#d34f33",
    "#93234b",
)
JOINTS = ("#825aad", "#1e639f", "#159788", "#cf8645", "#dc4264", "#737d31")
EXCLUDED = ("#e8edf2", "#a7b5c3", "#4b202f")
INK = "#152f42"
MUTED = "#456073"


@dataclass(frozen=True)
class Scale:
    edges: tuple[float, ...]
    unit: str
    colors: tuple[str, ...] = CAPACITY

    def labels(self):
        if self.colors == JOINTS:
            return ("Pan", "Lift", "Elbow", "Forearm roll", "Wrist pitch", "Wrist roll")
        return [f"{n:g}" for n in self.edges]


@dataclass
class Row:
    label: str
    mask: GridMask
    values: Iterable[np.ndarray]


def tiles(mask: GridMask, field: np.ndarray, scale: Scale) -> str:
    """One path per swatch, merging contiguous cells within each scanline."""
    grid = mask.grid
    codes = np.where(mask.reachable, 1, 0)
    bins = np.searchsorted(scale.edges, field, side="right") if scale.edges else field
    codes[mask.valid] = np.where(np.isnan(field), 2, 3 + bins)
    paths = [[] for _ in (*EXCLUDED, *scale.colors)]
    for y, line in enumerate(codes[::-1]):
        x = 0
        for end in [*np.flatnonzero(np.diff(line)) + 1, grid.columns]:
            width = end - x
            paths[line[x]].append(f"M{x} {y}h{width}v1h-{width}Z")
            x = end
    return "".join(
        f'<path fill="{color}" d="{"".join(path)}"/>'
        for color, path in zip((*EXCLUDED, *scale.colors), paths, strict=True)
        if path
    )


def chart(title: str, columns: tuple[str, ...], scale: Scale, rows: list[Row]) -> str:
    grid = rows[0].mask.grid
    width = 1320
    # Identical pixels per metre on both axes.
    cell = 360 / grid.columns
    height = round(grid.rows * cell)
    stride = height + 76
    bottom = 120 + len(rows) * stride
    out = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {bottom + 62}" width="{width}" height="{bottom + 62}" font-family="Liberation Sans, Arial, sans-serif">',
        f"<title>{escape(title)}</title>",
        '<rect width="100%" height="100%" fill="#fafbfc"/>',
    ]

    def text(x, y, value, size=15, color=MUTED, anchor="start", bold=False):
        out.append(
            f'<text x="{x}" y="{y}" text-anchor="{anchor}" font-size="{size}" font-weight="{700 if bold else 400}" fill="{color}">{escape(value)}</text>'
        )

    text(36, 39, title, 27, INK, bold=True)
    text(
        width - 36,
        39,
        f"REAR ARM    /    {grid.step * 1000:g} mm cells",
        16,
        MUTED,
        "end",
        True,
    )
    text(36, 80, scale.unit, 17, INK, bold=True)
    swatch = 1056 // len(scale.colors)
    for i, (color, label) in enumerate(
        zip(
            scale.colors,
            scale.labels() if not scale.edges else ["", *scale.labels()],
            strict=True,
        )
    ):
        x = 224 + i * swatch
        out.append(
            f'<rect x="{x}" y="62" width="{swatch}" height="22" fill="{color}"/>'
        )
        if scale.edges:
            text(x, 103, label, 15, INK, "middle")
        else:
            text(x + swatch // 2, 79, label, 15, "white", "middle", True)

    for r, row in enumerate(rows):
        y = 159 + stride * r
        for i, (col, field) in enumerate(zip(columns, row.values, strict=True)):
            x = 64 + i * 430
            text(x, y - 14, col, 18, INK, bold=True)
            text(x + 360, y - 14, row.label, 16, MUTED, "end")
            out.append(
                f'<g transform="translate({x} {y}) scale({cell:g})" shape-rendering="crispEdges">{tiles(row.mask, field, scale)}</g>'
            )
            for tick in range(0, grid.columns + 1, 10):
                left = x + cell * tick
                text(
                    left,
                    y + height + 22,
                    f"{tick * grid.step:.1f}",
                    14,
                    MUTED,
                    "middle",
                )
                out.append(
                    f'<path d="M{left} {y}v{height}" stroke="white" opacity=".35"/>'
                )
            for tick in range(0, grid.rows + 1, 10):
                top = y + height - cell * tick
                text(x - 9, top + 5, f"{tick * grid.step:.1f}", 14, MUTED, "end")
                out.append(f'<path d="M{x} {top}h360" stroke="white" opacity=".35"/>')
    text(
        36,
        bottom + 32,
        "Horizontal   Forward (m)       /       Vertical   Height (m)",
        16,
        INK,
        bold=True,
    )
    for x, color, label in zip(
        (634, 835, 1053),
        EXCLUDED,
        ("Outside travel", "Excluded by screen", "Over budget empty"),
        strict=True,
    ):
        out.append(
            f'<rect x="{x}" y="{bottom + 17}" width="17" height="17" fill="{color}"/>'
        )
        text(x + 24, bottom + 31, label, 16, INK)
    return "\n".join([*out, "</svg>", ""])


def maps(studies: dict[str, Study]) -> dict[str, str]:
    """Use common physical scales across both orientations and all spring cases."""
    output = {}

    def add(key, title, scale, rows, columns=None):
        if columns is None:
            columns = tuple(next(iter(studies.values())).cases)
        output[f"hardware/workspace-{key}.svg"] = chart(title, columns, scale, rows)

    limits = []
    for budget, label, edges in (
        ("rated", "Rated", (0.5, 0.8, 1, 1.15, 1.3, 1.5, 1.75, 2, 2.5, 3)),
        ("brief", "Brief", (1, 2, 2.5, 3, 3.5, 4, 4.5, 5, 6, 7)),
    ):
        payload = []
        for name, study in studies.items():
            budgets = [getattr(case, budget) for case in study.cases.values()]
            payload.append(Row(name, study.mask, [b.payload for b in budgets]))
            limits.append(
                Row(
                    f"{name}  /  {label}",
                    study.mask,
                    [np.where(b.empty_ok, b.limiting, np.nan) for b in budgets],
                )
            )
        add(budget, f"{label} payload ceiling", Scale(edges, "Payload  /  kg"), payload)

        for metric, unit, title, step in (
            ("force", "N", "tip force", 3),
            ("acceleration", "m/s²", "tip acceleration", 5),
        ):
            stride = step * (3 if budget == "brief" else 1)
            rows = []
            for name, study in studies.items():
                data = getattr(getattr(study.cases["Active"], budget), metric)
                for offset, sign in ((0, "+"), (3, "−")):
                    rows.append(
                        Row(
                            f"{name}  /  {sign} direction",
                            study.mask,
                            data[:, offset : offset + 3].T,
                        )
                    )
            add(
                f"{metric}-{budget}",
                f"{label} {title}  ·  Active",
                Scale(tuple(range(stride, 11 * stride, stride)), unit),
                rows,
                ("X   Forward / back", "Y   Left / right", "Z   Up / down"),
            )

    add(
        "limits",
        "First drive to reach its payload limit",
        Scale((), "Drive", JOINTS),
        limits,
    )
    add(
        "mass",
        "Effective tip mass  ·  Empty hand",
        Scale((0.3, 0.4, 0.5, 0.75, 1, 1.5, 2, 3, 5, 10), "Mass  /  kg", COST),
        [Row(name, s.mask, s.mass.T) for name, s in studies.items()],
        ("X   Forward", "Y   Sideways", "Z   Vertical"),
    )
    add(
        "balance",
        "Empty-hand force to counter residual imbalance",
        Scale((0.05, 0.1, 0.25, 0.5, 1, 1.5, 2, 3, 6, 12), "Force  /  N", COST),
        [
            Row(name, s.mask, [c.imbalance for c in s.cases.values()])
            for name, s in studies.items()
        ],
    )
    add(
        "heating",
        "Highest relative winding loss across the six drives",
        Scale(
            (0.001, 0.01, 0.03, 0.1, 0.25, 0.5, 0.75, 1, 1.5, 2), "× rated loss", COST
        ),
        [
            Row(
                f"{name}  /  {load}",
                s.mask,
                [getattr(c, key) for c in s.cases.values()],
            )
            for load, key in (("Empty", "heat_empty"), ("1 kg", "heat_loaded"))
            for name, s in studies.items()
        ],
    )
    authority = []
    for name, study in studies.items():
        for i, axis in ((1, "Lift"), (2, "Elbow")):
            high, low = study.active.high[:, i], study.active.low[:, i]
            fixed = study.fixed[:, i]
            authority.append(
                Row(
                    f"{name}  /  {axis}",
                    study.mask,
                    [fixed - low, high - fixed, high - low],
                )
            )
    add(
        "authority",
        "Spring adjustment range around the fixed setting",
        Scale((0.01, 0.025, 0.05, 0.1, 0.2, 0.3, 0.4, 0.5, 1, 2), "Torque  /  N·m"),
        authority,
        ("Decrease", "Increase", "Total span"),
    )
    return output
