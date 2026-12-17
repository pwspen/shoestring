"""Refresh the calculated sections of the top-level arm comparison."""

import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

from robot.arm import (
    balance,
    contributions,
    crank_study,
    metrics,
    parts,
    rear,
    spec,
    spring_sizing,
    stops,
    workspace,
    workspace_maps,
)

REPORT = Path("BENCHMARK.md")
PAYLOADS = (0, 0.5, 1, 1.5, 2.5)
AXES = ("Pan", "Lift", "Crank", "Forearm roll", "Wrist pitch", "Wrist roll", "Gripper")


def row(*cells) -> str:
    return "| " + " | ".join(map(str, cells)) + " |"


def group(values) -> str:
    return " / ".join(f"{v:.3f}" for v in values)


def reach_rows(label: str, model: metrics.Assembly, extended: metrics.Pose):
    slides = balance.slides(model.arm)
    short = tuple(
        replace(
            slide, limits=(slide.limits[0], max(slide.height, slide.limits[1] - 0.010))
        )
        for slide in slides
    )
    rated, peak = np.array(
        [parts.torque_limits(model.arm, j) for j in model.arm.joints[:-1]]
    ).T
    for point in (model.at(0.6, 0.3), model.at(1.1, 0.3), extended):
        fixed = workspace.Assist.fixed(
            metrics.assistance(slides, point.lift, point.fold)
        )
        active = workspace.active(slides, point)
        gravity = point.hold()
        slope = (point.hold(1) - gravity)[None, :]
        cases = (
            (fixed, rated),
            (workspace.active(short, point), rated),
            (active, rated),
            (active, peak),
        )
        results = [
            workspace.ceilings(gravity, slope, limits, mode) for mode, limits in cases
        ]
        caps = [
            f"{kg.item():.3f}" if np.isfinite(kg.item()) else "Over empty"
            for kg, _ in results
        ]
        yield row(label, group(point.tip[::2]), *caps, AXES[results[2][1].item()])


def sections(base: spec.Arm, assembly: metrics.Assembly) -> dict[str, str]:
    arm = assembly.arm
    configured = balance.slides(arm)
    tuned = metrics.retune(arm, crank_study.reference(base))
    minimum = stops.cushions(arm)[2].commands[0]
    extended = assembly.pose(minimum, minimum)
    shared = assembly.at(0.6, 0.3)
    assist = metrics.assistance(configured, extended.lift, extended.fold)
    active = workspace.active(configured, extended)
    demand = extended.hold()
    ratings = [parts.torque_limits(arm, j) for j in arm.joints]
    rated = np.array([r for r, _ in ratings[:-1]])
    sections = {}
    mass, inertia, tip, reach = [], [], [], []
    for label, model in (("Rear", assembly), ("Standard", metrics.Assembly(base))):
        minimum = stops.cushions(model.arm)[2].commands[0]
        pose = model.pose(minimum, minimum)
        reach.extend(reach_rows(label, model, pose))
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
    sections["reach"] = "\n".join(reach)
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
        hold = "—" if axis == "Gripper" else f"{continuous + active.high[i]:.3f}"
        limits.append(row(axis, f"{continuous:.3f}", f"{peak:.3f}", hold))
    sections["limits"] = "\n".join(limits)

    rows = []
    for kg in PAYLOADS:
        net = active.effort(extended.hold(kg))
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
        adjustable = workspace.active(configured, pose)
        fixed = metrics.assistance(configured, pose.lift, pose.fold)
        for kg in PAYLOADS:
            load = pose.hold(kg)
            comparison.append(
                row(
                    label,
                    kg,
                    group(load[1:3]),
                    group((load - fixed)[1:3]),
                    group(adjustable.effort(load)[1:3]),
                    f"{load[4]:.3f}",
                )
            )
    sections["comparison"] = "\n".join(comparison)
    slope = extended.hold(1) - demand
    capacities = []
    for name, springs_at_pose in (
        ("Unassisted", np.zeros_like(assist)),
        ("Fixed", assist),
        ("Active", active.high),
    ):
        limits_kg = (rated - demand + springs_at_pose)[[1, 2, 4]] / slope[[1, 2, 4]]
        capacities.append(
            row(name, *("Over empty" if v < 0 else f"{v:.3f}" for v in limits_kg))
        )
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
                        *(
                            f"{result.area(study.mask.grid, kg):.4f}"
                            for kg in (0, 0.5, 1, 1.3, 1.5, 2, 2.5)
                        ),
                    )
                )
    return "\n".join(rows)


def sizing(arm: spec.Arm, studies: dict[str, workspace.Study]) -> str:
    rows = []
    for label, design in crank_study.variants(arm):
        trial = crank_study.trial(design, studies if design is arm else None)
        g, s = design.arm, design.balance.crank
        performance = (
            ("Excluded", "—", "—", "—")
            if trial.areas is None
            else (*(f"{v:.4f}" for v in trial.areas), f"{trial.median_force:.2f}")
        )
        rows.append(
            row(
                label,
                f"{g.anchor * 1000:.1f} / {g.anchor_angle:.2f}",
                f"{s.rate:.1f} / {s.cable * 1000:.1f}",
                group(trial.range_nm),
                f"{trial.eye_gap_mm:.2f}",
                f"{trial.peak_n:.0f} / {trial.peak_screw_nm:.3f}",
                *performance,
            )
        )
    return "\n".join(rows)


def spring_tables(arm: spec.Arm) -> dict[str, str]:
    candidates, targets = [], []
    for axis in spring_sizing.axes(arm):
        name = axis.name.title()
        joint = "shoulder_lift" if axis.name == "lift" else "elbow_flex"
        rated, _ = parts.torque_limits(arm, arm.joints[arm.index[joint]])
        options = spring_sizing.search(arm, axis)
        if not options:
            candidates.append(row(name, "No passing combination", *(["—"] * 7)))
        for trial in options:
            slide = axis.slide(trial.design)
            s = slide.spring
            candidates.append(
                row(
                    name,
                    s.part,
                    f"{slide.radius * 1000:g} / {math.degrees(slide.phase):.2f}",
                    f"{s.cable * 1000:g}",
                    "–".join(f"{height * 1000:g}" for height in slide.limits),
                    f"{trial.peak_n:.1f}",
                    f"{trial.screw_nm:.3f}",
                    f"{trial.residual:.3f}",
                    f"{rated - trial.residual:+.3f}",
                )
            )
        rate, stroke, low, high, gap = spring_sizing.requirement(arm, axis)
        targets.append(
            row(
                name,
                f"{axis.radius * 1000:g} / {axis.ideal_phase:.2f}",
                f"{rate / 1000:.3f}",
                f"{stroke * 1000:.1f}",
                f"{low:.1f}–{high:.1f}",
                f"{gap:.2f}" if name == "Crank" else "—",
            )
        )
    return {"auto-springs": "\n".join(candidates), "spring-targets": "\n".join(targets)}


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
    studies = workspace.study(assembly)
    tables = sections(base, assembly)
    tables.update(spring_tables(base))
    tables["coverage"] = coverage(studies)
    tables["sizing"] = sizing(assembly.arm, studies)
    models = {
        "Standard": contributions.breakdown(metrics.Assembly(base)),
        "Rear": contributions.breakdown(assembly),
    }
    return {
        path: render(path.read_text(), tables),
        path.parent / "hardware/contributions.svg": contributions.chart(models),
        path.parent / "src/robot/dashboard/parts.html": contributions.report(models),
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
