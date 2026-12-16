"""Refresh the calculated sections of the top-level arm comparison."""

import math
import sys
from pathlib import Path

import numpy as np

from robot.arm import balance, metrics, parts, rear, spec, workspace, workspace_maps

REPORT = Path("BENCHMARK.md")
PAYLOADS = (0, 0.5, 1, 1.5, 2.5)
AXES = ("Pan", "Lift", "Crank", "Forearm roll", "Wrist pitch", "Wrist roll", "Gripper")


def row(*cells) -> str:
    return "| " + " | ".join(map(str, cells)) + " |"


def group(values) -> str:
    return " / ".join(f"{v:.3f}" for v in values)


def sections(base: spec.Arm, assembly: metrics.Assembly) -> dict[str, str]:
    arm = assembly.arm
    configured = balance.slides(arm)
    tuned = metrics.retune(arm, base)
    extended = assembly.pose(17, 17)
    shared = assembly.at(0.6, 0.3)
    assist = metrics.assistance(configured, extended.lift, extended.fold)
    demand = extended.hold()
    ratings = [parts.torque_limits(arm, j) for j in arm.joints]
    rated = np.array([r for r, _ in ratings[:-1]])
    sections = {}
    mass, inertia, tip = [], [], []
    for label, model in (("Rear", assembly), ("Standard", metrics.Assembly(base))):
        pose = model.pose(17, 17)
        mass.append(
            row(
                label,
                f"{pose.tip[0] * 1000:.0f}",
                *(
                    f"{v:.3f}"
                    for v in (model.total, model.moving, model.swing, model.distal)
                ),
            )
        )
        inertia.append(
            row(
                label,
                group(pose.diagonal()),
                group(pose.diagonal(1)),
                group(model.pose(90, 90).diagonal()),
            )
        )
        point = model.at(0.6, 0.3)
        tip.append(
            row(label, f"{point.lift:.2f} / {point.fold:.2f}", group(point.apparent()))
        )
    sections["mass"] = "\n".join(mass)
    sections["inertia"] = "\n".join(inertia)
    sections["tip"] = "\n".join(tip)

    springs = []
    for label, design, slides in (
        ("Standard", base, balance.slides(base)),
        ("Rear as drawn", arm, configured),
        ("Rear retuned", arm, tuned),
    ):
        springs.append(
            row(
                label,
                f"{slides[0].height * 1000:.0f}",
                group(s.spring.rate for s in slides),
                group(s.spring.cable * 1000 for s in slides),
                f"{math.degrees(slides[1].phase):.2f}",
                group(metrics.residuals(design, slides)),
            )
        )
    sections["springs"] = "\n".join(springs)

    limits = []
    for i, (axis, (continuous, peak)) in enumerate(zip(AXES, ratings, strict=True)):
        hold = "—" if axis == "Gripper" else f"{continuous + assist[i]:.3f}"
        limits.append(row(axis, f"{continuous:.3f}", f"{peak:.3f}", hold))
    sections["limits"] = "\n".join(limits)

    rows = []
    for kg in PAYLOADS:
        net = extended.hold(kg) - assist
        usage = abs(net) / rated
        rows.append(
            row(
                kg,
                *(f"{v:.3f}" for v in net),
                f"{AXES[usage.argmax()]} {usage.max():.0%}",
            )
        )
    sections["hold"] = "\n".join(rows)

    comparison = []
    for label, pose in (("Extended", extended), ("Shared point", shared)):
        for kg in PAYLOADS:
            load = pose.hold(kg)
            comparison.append(
                row(
                    label,
                    kg,
                    group(load[1:3]),
                    *(
                        group((load - metrics.assistance(s, pose.lift, pose.fold))[1:3])
                        for s in (configured, tuned)
                    ),
                    f"{load[4]:.3f}",
                )
            )
    sections["comparison"] = "\n".join(comparison)
    slope = extended.hold(1) - demand
    capacities = []
    for name, springs_at_pose in (
        ("Rear as drawn", assist),
        ("Rear retuned", metrics.assistance(tuned, 17, 17)),
    ):
        limits_kg = (rated - demand + springs_at_pose)[[1, 2, 4]] / slope[[1, 2, 4]]
        capacities.append(row(name, *(f"{v:.2f}" for v in limits_kg)))
    sections["capacity"] = "\n".join(capacities)
    return sections


def coverage(studies: dict[str, workspace.Study]) -> str:
    rows = []
    for name, study in studies.items():
        for label, case in study.cases.items():
            for budget, result in (("Rated", case.rated), ("Brief", case.brief)):
                rows.append(
                    row(
                        name,
                        label,
                        budget,
                        *(f"{result.area(study.mask.grid, kg):.4f}" for kg in PAYLOADS),
                    )
                )
    return "\n".join(rows)


def render(source: str, tables: dict[str, str]) -> str:
    for key, value in tables.items():
        start = f"<!-- benchmark {key} -->"
        end = "<!-- end -->"
        if source.count(start) != 1:
            raise ValueError(f"expected one benchmark section for {key}")
        prefix, table = source.split(start)
        body, suffix = table.split(end, 1)
        # Keep the human-written header and the frozen reference rows.
        header, rule, *rows = body.strip().splitlines()
        reference = [line for line in rows if line.startswith("| B601-")]
        body = "\n".join(["", header, rule, *reference, value, ""])
        source = prefix + start + body + end + suffix
    return source


def outputs(path: Path = REPORT) -> dict[Path, str]:
    base = spec.load()
    assembly = metrics.Assembly(rear.layout(base))
    studies = workspace.study(assembly, base)
    tables = sections(base, assembly)
    tables["coverage"] = coverage(studies)
    return {
        path: render(path.read_text(), tables),
        **{
            path.parent / name: svg
            for name, svg in workspace_maps.maps(studies).items()
        },
    }


if __name__ == "__main__":
    for output, data in outputs(
        Path(sys.argv[1]) if len(sys.argv) > 1 else REPORT
    ).items():
        if not output.exists() or output.read_text() != data:
            output.parent.mkdir(parents=True, exist_ok=True)
            output.write_text(data)
