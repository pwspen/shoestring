"""Build a checked fit pack without talking to any motors or printers."""

import csv
import json
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np

from . import topology, traction
from .assembly import orient, prints, scene
from .check import LABELS, check_tools, sweep
from .drive import Drive, select
from .layout import P
from .stress import study


def build(root):
    folder = root / "trio"
    folder.mkdir(parents=True, exist_ok=True)
    d = select()
    parts = prints(d)
    tools = check_tools(parts)
    data = sweep(d)
    cases = study()
    files = []

    def save(name, content):
        path = folder / name
        path.write_bytes(content)
        files.append(path)

    summary = [
        "# Three-axis fit study · HOLD powered use",
        "",
        *traction.rows(d),
        "Nominal mm. Two strands at 1° steps. Margins at the moving tangencies exclude the cord radius.",
        "",
        "| Pitch diameters | Pinion edge | Drum edge | Min wrap ° |",
        "|---|---:|---:|---:|",
    ]
    for r in P.radii:
        a, b, c = Drive(r).margins()
        summary.append(f"| {2 * r:g}/{4 * r:g} | {a:.2f} | {b:.2f} | {c:.1f} |")
    summary.extend(
        [
            "",
            f"Selected {2 * d.r:g}/{4 * d.r:g}. {tools} tool and fit interference checks passed.",
            "",
            "| Part | Print bounds mm | Solid cm³ |",
            "|---|---|---:|",
        ]
    )
    for name, body in parts.items():
        m = orient(name, body)
        save(name + ".stl", m.export(file_type="stl"))
        summary.append(
            f"| {name} | {' × '.join(f'{x:.1f}' for x in m.extents)} | {m.volume / 1000:.1f} |"
        )
    for angle, name in [(0, "extended"), (90, "assembly"), (180, "folded")]:
        save(name + ".glb", scene(parts, d, angle).export(file_type="glb"))
    (root / "assembly.glb").write_bytes((folder / "assembly.glb").read_bytes())
    labels = LABELS
    with (folder / "sweep.csv").open("w") as out:
        writer = csv.writer(out)
        writer.writerow(labels)
        writer.writerows(data)
    files.append(folder / "sweep.csv")
    summary.extend(
        [
            "",
            "Minimum envelope gaps in mm (10 mm search limit, intended stop contact at 180°)",
            "",
        ]
    )
    for label, value in zip(labels[1:], np.min(data, axis=0)[1:], strict=True):
        summary.append(f"- {label} {value:.2f}")
    summary.extend(
        [
            "",
            "Lift web coupon. See trio.md for assumptions and limits.",
            "",
            "| End width | Mesh | Max mm | P95 MPa | Peak MPa |",
            "|---:|---:|---:|---:|---:|",
        ]
    )
    for i, c in enumerate(cases):
        if i == 6:
            summary.extend(
                [
                    "",
                    "Cheek clamped at floor, without ribs.",
                    "",
                    "| Foot diameter | Mesh | Max mm | P95 MPa | Peak MPa |",
                    "|---:|---:|---:|---:|---:|",
                ]
            )
        summary.append(
            f"| {2 * c['width']} | {c['h']} | {c['max_vertex_mm']:.5f} | {c['vm_p95_MPa']:.3f} | {c['vm_peak_MPa']:.3f} |"
        )
    analysis = topology.optimize(d)
    save("topology.json", json.dumps(analysis, indent=2).encode())
    summary.extend(
        [
            "",
            "## Web search",
            "",
            f"Selected windows at {analysis['selected']} degrees. {len(analysis['trials'])} candidate patterns screened against the annular baseline.",
            "",
            "Worst ratio of relieved to solid strain energy across 10 cases, limited to "
            + str(P.work_ratio)
            + ". See topology.json for mesh sensitivity and load resultants.",
            "",
        ]
    )
    for result in analysis["results"]:
        summary.append(f"- {result['mesh']} mm target mesh · {result['worst']:.3f}")
    save("stress.json", json.dumps(cases, indent=2).encode())
    save("report.md", ("\n".join(summary) + "\n").encode())
    with ZipFile(folder / "trio.zip", "w", ZIP_DEFLATED) as archive:
        for path in files:
            archive.write(path, path.name)
        archive.write("hardware/trio.md", "trio.md")
    print(folder / "trio.zip")


if __name__ == "__main__":
    build(Path("build"))
