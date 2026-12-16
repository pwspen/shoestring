"""Readable comparisons accompanying the complete numerical results."""

from robot.arm.fea.study import blanks
from robot.arm.sheet import dxf


def table(rows):
    yield "| Design | Pair g | Pair cut mm | Max mm | VM P95 MPa | VM peak MPa | Offset mm | Skew mrad | Worst work ratio | Within limits |"
    yield "|---|---:|---:|---:|---:|---:|---:|---:|---:|---|"
    for result in rows:
        e = result["envelope"]
        yield (
            f"| {result['design']} | {result['mass_g']:.1f} | {result['cut_length_mm']:.0f} | "
            f"{e['max_vertex_mm']:.4f} | {e['vm_p95_MPa']:.1f} | {e['vm_peak_MPa']:.1f} | "
            f"{e['offset_mm']:.4f} | {e['skew_mrad']:.2f} | {result['ratios']['work_Nmm']:.3f} | "
            f"{'yes' if result['within_limits'] else 'no'} |"
        )


def lines(data):
    check = data["verification"]
    yield "# Fork screening study"
    yield ""
    yield f"Lightest trial passing both screens and mesh check **{data['selected'] or 'none'}**. Trial DXFs are for review only."
    yield ""
    yield (
        f"Shoulder strip mean tip {check['meshes'][-1]['mean_tip_mm']:.4f} mm, "
        f"beam {check['beam_mm']:.4f} mm, last mesh change {check['last_change']:.2%}."
    )
    yield ""
    yield (
        "Independent maxima over both fixtures, all poses, disturbances and load splits. "
        "Compliance ratios compare identical cases against uncut production stock. "
        "See `src/robot/arm/fea/fork.md` for screening limits and model assumptions. Local peak stress is mesh sensitive."
    )
    for name in ("refined", "coarse"):
        rows = data[name]
        yield f"\n## {name.capitalize()} at {rows[0]['mesh_mm']:g} mm\n"
        yield from table(rows)
    yield "\n## Mesh changes by design\n"
    yield "| Design | Max work change | Max displacement change | VM P95 change | Peak change |"
    yield "|---|---:|---:|---:|---:|"
    for result in data["refined"]:
        change = result["mesh_change"]
        yield (
            f"| {result['design']} | {change['work_Nmm']:.2%} | {change['max_vertex_mm']:.2%} | "
            f"{change['vm_p95_MPa']:.2%} | {change['vm_peak_MPa']:.2%} |"
        )
    yield "\n## Stock and fasteners in mm\n"
    yield "Keep the sleeve and rod planes fixed. Check both M6 stacks, tab reach and axle retention on thinner gauges.\n"
    yield "| Stock | Thickness | M3 grip | Current bolt | Engagement | Required | Protrusion | 688 overhang | Extra rod spacing per side |"
    yield "|---|---:|---:|---:|---:|---:|---:|---:|---:|"
    for r in data["refined"]:
        if r["cuts_mm"]:
            continue
        s = r["stack"]
        yield (
            f"| {r['stock']} | {r['thickness_mm']:.4f} | {s['grip_mm']:.3f} | {s['bolt_mm']:.1f} | "
            f"{s['engagement_mm']:.3f} | {s['required_mm']:.2f} | {s['protrusion_mm']:.3f} | "
            f"{s['bearing_overhang_mm']:.3f} | {s['extra_shim_mm']:.3f} |"
        )
    yield "\n## Refined trial circles\n"
    yield "Centres relative to the axle in sheet coordinates and diameter, all in mm.\n"
    for r in data["refined"]:
        if r["cuts_mm"]:
            circles = ", ".join(
                f"({x:.2f}, {y:.2f}) Ø{d:.2f}" for x, y, d in r["cuts_mm"]
            )
            yield f"- {r['design']} {circles} ({'passes' if r['accepted'] else 'rejected'})"
    yield "\n## Fixture and load sensitivity\n"
    yield "| Design | Fixture / case | Clearance ear share | Max mm | Offset mm | Span change mm | Skew mrad | Work N mm |"
    yield "|---|---|---:|---:|---:|---:|---:|---:|"
    for r in data["refined"]:
        for case, rows in r["pairs"].items():
            for v in rows:
                yield (
                    f"| {r['design']} | {case} | {v['share']:.0%} | {v['max_vertex_mm']:.4f} | "
                    f"{v['offset_mm']:.4f} | {v['span_change_mm']:.4f} | {v['skew_mrad']:.3f} | {v['work_Nmm']:.3f} |"
                )


def export_trials(arm, out, trials):
    for name, cuts in trials.items():
        directory = out / "trials" / name
        directory.mkdir(parents=True, exist_ok=True)
        for plate in blanks(arm, cuts):
            (directory / f"{plate.name}.dxf").write_text(dxf(plate))


def tradeoff(data):
    """Plot both resolutions against the uncut stock at the corresponding mesh."""
    series = []
    for level, label in (("coarse", "Screen"), ("refined", "Refined")):
        base, *rows = data[level]
        trials = [row for row in rows if row["cuts_mm"]]
        series.append(
            {
                "name": label,
                "x": [round(base["mass_g"] - row["mass_g"], 2) for row in trials],
                "y": [
                    round(100 * (row["ratios"]["work_Nmm"] - 1), 2) for row in trials
                ],
            }
        )
    series.append(
        {
            "name": "Compliance limit",
            "kind": "line",
            "x": [0, max(series[0]["x"])],
            "y": [round(100 * (data["limits"]["work_Nmm"] - 1), 2)] * 2,
        }
    )
    return {
        "title": "¼″ fork cutouts relative to the uncut pair",
        "kind": "points",
        "x": {"label": "Pair mass saved (g)"},
        "y": {"label": "Worst compliance increase (%)"},
        "series": series,
    }
