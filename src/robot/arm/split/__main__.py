"""Build both inspection poses and the editable split arm assembly."""

from pathlib import Path

from robot.arm import cad, spec, stops
from robot.arm.split import check, export


def report(arm):
    base = spec.load()
    angle = stops.cushions(base)[2].commands[0]
    before, after = (check.measures(a, angle, angle) for a in (base, arm))
    yield "# Split elbow study · HOLD"
    yield ""
    yield f"Closed pinch at {angle}° lift and fold, straight wrist. Empty, other axes locked. Gravity before assistance. Loaded uses a 1 kg point at pinch."
    yield ""
    yield "| Measure | Standard | Split | Change |"
    yield "|---|---:|---:|---:|"
    for label, key, i in (
        ("Mass beyond turret (kg)", "mass", 0),
        ("Elbow outward (kg)", "mass", 1),
        ("Lift inertia (kg m²)", "inertia", 0),
        ("Elbow inertia (kg m²)", "inertia", 1),
        ("Loaded elbow inertia (kg m²)", "loaded", 1),
        ("Roll inertia (kg m²)", "inertia", 2),
        ("Lift gravity (Nm)", "gravity", 0),
        ("Elbow gravity (Nm)", "gravity", 1),
    ):
        old, new = before[key][i], after[key][i]
        yield f"| {label} | {old:.6f} | {new:.6f} | {new / old - 1:+.1%} |"
    yield ""
    yield "## Travel, tracking and sensing"
    yield ""
    metrics = check.loads(arm) | check.tracking(arm) | check.routes(arm)
    metrics["Cable to cable gap, capped at 5 mm (mm)"] = check.cable_gaps(arm)[0] * 1000
    for label, value in metrics.items():
        yield f"- {label} = {value:.4f}"
    worst = check.measures(arm, pitch=arm.tripod.axis_limits[0])["roll_load"]
    yield f"- Roll gravity at full pitch with 1 kg pinch, worst gravity direction = {worst:.3f} Nm"
    yield ""
    yield "## Padded contacts"
    yield ""
    yield "Illustrative 3 rad/s impact with 1 kg, peak drive continuing into the pad. Mean load only. Excludes gravity and coupled motion."
    yield ""
    for side, travel, energy, force, pressure in check.impacts(arm, after["loaded"][1]):
        yield f"- {side} · {travel:.2f}° crush · {energy:.2f} J kinetic · {force:.0f} N · {pressure:.2f} MPa"
    yield ""
    yield "## Sampled minimum clearances"
    yield ""
    gaps = check.clearance(arm)
    for label, (distance, a, b) in gaps.items():
        detail = f" ({a} / {b})" if a else " or more"
        yield f"- {label} = {distance * 1000:.3f} mm{detail}"
    yield ""
    yield "See hardware/split.md for coverage and limitations. Hold all cutting, ordering and powered motion."


def main():
    arm = spec.load(split=True)
    folder = Path("build/split")
    export.write(arm, folder)
    expected = cad.write(arm, folder / "arm.json", three_finger=True)
    print("Target with floor references", expected)
    text = "\n".join(report(arm)) + "\n"
    (folder / "report.md").write_text(text)
    print(text)


if __name__ == "__main__":
    main()
