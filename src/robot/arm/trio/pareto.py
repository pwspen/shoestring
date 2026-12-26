"""Compare the rotor's effective stiffness at matched loads and mesh pitch."""

from typing import NamedTuple


class Sample(NamedTuple):
    grams: float
    stiffness: float
    case: str
    target: float
    walls: int
    infill: float
    selected: bool = False


def limiting_case(reference, cases):
    # For a fixed load pattern, effective stiffness is proportional to
    # 1/(F.T @ u). Compare one pattern at a time so that force levels cancel.
    return min(
        (100 * case["work"] / cases[name]["work"], name)
        for name, case in reference.items()
    )


def points(analysis):
    rows = analysis["records"]
    pitch = min(rows[0]["meshes"], key=float)
    reference = rows[0]["meshes"][pitch]
    for index, row in enumerate(rows[1:], 1):
        if row["reject"]:
            continue
        profile = row.get("profile", analysis["profile"])
        yield Sample(
            row["grams"],
            *limiting_case(reference, row["meshes"][pitch]),
            row["target"],
            profile["walls"],
            profile["infill"],
            index == analysis["selected"],
        )
        trials = (
            analysis["trials"]
            if index == analysis["selected"]
            else row.get("trials", ())
        )
        for trial in trials:
            if trial.get("reject"):
                continue
            if (
                trial["walls"] == profile["walls"]
                and trial["infill"] == profile["infill"]
            ):
                continue
            if float(pitch) != trial["pitch"]:
                raise ValueError("Mismatched print and reference meshes")
            yield Sample(
                trial["grams"],
                *limiting_case(reference, trial["cases"]),
                row["target"],
                trial["walls"],
                trial["infill"],
                False,
            )


def frontier(samples):
    best = 0
    for sample in sorted(samples, key=lambda p: (p.grams, -p.stiffness)):
        if sample.stiffness > best:
            yield sample
            best = sample.stiffness


def plot(analysis):
    samples = list(points(analysis))

    def series(name, rows, kind="points"):
        return {
            "name": name,
            "kind": kind,
            "x": [row.grams for row in rows],
            "y": [row.stiffness for row in rows],
        }

    selected = next(row for row in samples if row.selected)
    groups = [series("Pareto frontier", list(frontier(samples)), "line")]
    for walls in sorted({row.walls for row in samples}):
        group = [row for row in samples if row.walls == walls and not row.selected]
        if group:
            groups.append(series(f"{walls} walls", group))
    groups.append(
        series(
            f"Selected · {selected.target:.0%} target, {selected.walls} walls, {selected.infill:.0%} fill",
            [selected],
        )
    )
    return {
        "title": "Elbow rotor · minimum relative stiffness across ten load cases",
        "kind": "points",
        "x": {"label": "Estimated PETG mass (g)"},
        "y": {"label": "Worst-case stiffness (% of reference, higher is better)"},
        "series": groups,
    }


def report(analysis):
    samples = list(points(analysis))
    optimal = set(frontier(samples))
    yield "### Stiffness versus printed mass"
    yield ""
    yield "Compare each load case with the reference rotor at the same load on the finer mesh. The minimum reference-to-candidate compliance ratio across ten cases sets the plotted stiffness. Higher is better. The frontier shows the lightest simulated option for each new high in stiffness. Connecting lines show trends only."
    yield ""
    yield "Drive labels give the angle in degrees and torque direction. Tip 1 loads bend the arm in its plane and tip 2 loads bend it sideways. The last number gives the sign. Each point uses the maximum whole-percent infill within budget for that shape and wall count. The finalists are checked on both mesh pitches. Other points show finer-mesh estimates."
    yield ""
    yield "| Target | Walls | Gyroid | g | Relative stiffness | Limiting case | Pareto |"
    yield "|---:|---:|---:|---:|---:|---|---|"
    for row in sorted(samples):
        grams, ratio, case, target, walls, fill, selected = row
        yield f"| {target:.0%}{' selected' if selected else ''} | {walls} | {fill:.0%} | {grams:.1f} | {ratio:.1f}% | {case} | {'Yes' if row in optimal else '—'} |"
    yield ""
