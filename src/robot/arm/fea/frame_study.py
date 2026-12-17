"""Run a reproducible screen of shoulder and balance cutouts."""

import argparse
import json
from dataclasses import asdict
from pathlib import Path

from robot.arm import spec
from robot.arm.fea import frame, relief, verify
from robot.arm.fea.recording import Recorder
from robot.arm.sheet import dxf


def lines(name, data):
    yield f"# {name} cutout screen"
    yield ""
    yield f"Lightest trial within the relative limits **{data['selected'] or 'none'}**. All DXFs are for review only."
    if len(data["screen"]) == 1:
        yield "No circular cut met the radius and clearance rules."
    yield ""
    yield "See `src/robot/arm/fea/frame.md` for load cases, limits and fixture assumptions. Each ratio uses the worst matched case."
    for key in ("refined", "screen"):
        yield f"\n## {key.capitalize()}\n"
        yield "| Design | g | Cut mm | Max mm | P95 MPa | Peak MPa | Work ratio | Travel ratio | P95 ratio | Mesh Δ work | Result |"
        yield "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|"
        for label, row in data[key].items():
            delta = f"{row['mesh_change']['work_Nmm']:.2%}" if key == "refined" else "–"
            result = (
                "base"
                if label == "current"
                else "pass"
                if row.get("accepted", row["passes"])
                else "reject"
            )
            values = row["cases"].values()
            ratios = row["ratios"]
            yield (
                f"| {label} | {row['mass_g']:.1f} | {row['cut_mm']:.1f} | "
                f"{max(x['max_vertex_mm'] for x in values):.4f} | "
                f"{max(x['vm_p95_MPa'] for x in values):.2f} | "
                f"{max(x['vm_peak_MPa'] for x in values):.2f} | "
                f"{ratios['work_Nmm']:.3f} | {ratios['max_vertex_mm']:.3f} | "
                f"{ratios['vm_p95_MPa']:.3f} | {delta} | {result} |"
            )
    yield "\n## Refined cases\n"
    yield "| Design | Case | Movement mm | Work N mm | P95 MPa | Peak MPa |"
    yield "|---|---|---:|---:|---:|---:|"
    for row in data["refined"].values():
        for item in [row, row["joined"]] if "joined" in row else [row]:
            for case, v in item["cases"].items():
                yield (
                    f"| {item['design']} | {case} | {v['max_vertex_mm']:.5f} | "
                    f"{v['work_Nmm']:.3f} | {v['vm_p95_MPa']:.2f} | {v['vm_peak_MPa']:.2f} |"
                )


def web_plot(data):
    cases = ("low", "high", "raised", "folded")
    series = []
    for label in ("current", data["selected"]):
        if label is None:
            continue
        row = data["refined"][label]
        design = "Current" if label == "current" else "Trial"
        for result, style in ((row, "independent"), (row["joined"], "fully joined")):
            series.append(
                {
                    "name": f"{design} · {style}",
                    "y": [
                        round(abs(result["cases"][k]["return_mm"][2]), 3) for k in cases
                    ],
                }
            )
    return {
        "title": "Balance web lateral movement at the return axle",
        "kind": "bars",
        "x": {
            "label": "1 Low guides · 2 High guides · 3 Raised · 4 Folded",
            "values": list(range(1, len(cases) + 1)),
        },
        "y": {"label": "Movement (mm)"},
        "series": series,
    }


def run(arm, plate, out):
    out.mkdir(parents=True, exist_ok=True)
    rec = Recorder(out / "study.rrd", plate.name)
    try:
        data, trials = frame.study(arm, plate, rec)
    finally:
        rec.close()
    data["config"] = asdict(arm.frame_study)
    (out / "study.json").write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
    (out / "study.md").write_text("\n".join(lines(plate.name, data)) + "\n")
    if plate.name == "balance_web":
        (out / "return.plot.json").write_text(
            json.dumps(web_plot(data), allow_nan=False) + "\n"
        )
    for name, q in trials.items():
        (out / f"{name}_{q.name}.dxf").write_text(dxf(q))
    print(
        f"{plate.name} selected {data['selected'] or 'none'}. See {out / 'study.md'}."
    )


def main():
    arm = spec.load()
    plates = relief.sheets(arm)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plate", choices=[p.name for p in plates])
    parser.add_argument("--out", type=Path, default=Path("build/frame"))
    args = parser.parse_args()
    verify.cantilever()
    for plate in plates:
        if args.plate in (None, plate.name):
            run(arm, plate, args.out / plate.name)


if __name__ == "__main__":
    main()
