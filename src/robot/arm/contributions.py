"""Per-solid contributions to the empty arm benchmark."""

import json
from collections import defaultdict
from html import escape
from pathlib import Path

import numpy as np

from robot.arm import hubs, metrics, parts, stops, zones


def breakdown(model: metrics.Assembly) -> list[dict]:
    minimum = stops.cushions(model.arm)[2].commands[0]
    frames = {
        "Extended": model.motions(minimum, minimum),
        "Bent": model.motions(90, 90),
    }
    rows = []
    for body, solids in {
        **model.bodies,
        parts.WORLD: hubs.stationary(model.arm),
    }.items():
        for solid in solids:
            props = parts.mass_properties([solid])
            row = {"body": body, "part": solid.name, "grams": solid.mass * 1000}
            if isinstance(solid, parts.BankPart):
                row["group"] = "Actuator bank"
            for pose, motions in frames.items():
                matrix, _ = metrics.contribution(motions[body], props)
                row[pose] = np.diag(matrix)[:3].tolist()
            rows.append(row)
    return rows


def chart(models: dict) -> str:
    """Top parts and subassemblies in each model, scaled by share of the total."""
    svg = [
        (
            '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 980 680" '
            'font-family="system-ui,sans-serif" font-size="14" fill="#182d40">'
        ),
        '<rect width="980" height="680" fill="#f8fafc"/>',
    ]
    for column, (name, rows) in enumerate(models.items()):
        x = column * 490 + 20
        svg.append(
            f'<text x="{x}" y="32" font-size="21" font-weight="700">{name}</text>'
        )
        # Show the bank subtotal on the compact chart. The interactive report
        # expands the same group into its individual parts.
        items = []
        groups = defaultdict(list)
        for row in rows:
            if "group" in row:
                groups[row["body"], row["group"]].append(row)
            else:
                items.append(row)
        for (body, group), members in groups.items():
            items.append(
                {
                    "body": body,
                    "part": group,
                    "grams": sum(r["grams"] for r in members),
                    "Extended": np.sum([r["Extended"] for r in members], axis=0),
                }
            )
        for axis, label in enumerate(("Mass", "Pan", "Shoulder", "Elbow"), -1):
            y = 62 + (axis + 1) * 154
            color = "#087c76" if axis < 0 else "#5356bd"
            values = [
                (r["grams"] if axis < 0 else r["Extended"][axis], r) for r in items
            ]
            total = sum(value for value, _ in values)
            unit = f"{total:,.0f} g" if axis < 0 else f"{total:.3f} kg·m²"
            svg.append(
                f'<text x="{x}" y="{y}" fill="{color}" font-weight="700">{label} · {unit}</text>'
            )
            for value, row in sorted(values, key=lambda pair: -pair[0])[:5]:
                y += 23
                share = value / total
                part = escape(f"{row['body']} / {row['part']}".replace("_", " "))
                svg.append(
                    f'<text x="{x}" y="{y}">{part}</text>'
                    f'<rect x="{x + 262}" y="{y - 10}" width="138" height="10" fill="#e2e8ef"/>'
                    f'<rect x="{x + 262}" y="{y - 10}" width="{138 * share:.2f}" height="10" fill="{color}"/>'
                    f'<text x="{x + 454}" y="{y}" text-anchor="end">{share:.1%}</text>'
                )
    return "\n".join([*svg, "</svg>", ""])


def report(models: dict) -> str:
    template = Path(__file__).with_name("contributions.html").read_text()
    # Keep one solid per line and omit machine-dependent roundoff in Git.
    groups = {}
    for name, rows in models.items():
        groups[name] = [
            dict(
                row,
                zone=zones.ZONE[row["body"]],
                grams=round(row["grams"], 8),
                **{
                    pose: [round(v, 12) for v in row[pose]]
                    for pose in ("Extended", "Bent")
                },
            )
            for row in rows
        ]
    data = json.dumps(groups, ensure_ascii=False, allow_nan=False).replace(
        "<", r"\u003c"
    )
    data = data.replace('}, {"body"', '},\n{"body"')
    return template.replace("<!--DATA-->", data)
