"""One-sided static elbow torque on the selected as-exported rotor."""

import csv
import json
from dataclasses import replace
from pathlib import Path

import numpy as np

from robot.arm.fea.brick import Grid
from robot.arm.fea.printing import Layers, Print

from . import assembly, drive, rotor
from .layout import ZERO, P

LBF = 4.4482216152605


def solve(part, profile, layers, d, pitch):
    grid = Grid(part, pitch, P.young, P.poisson, profile)
    fixture, loads = rotor.boundary(d, grid)
    pairs = list(rotor.reversal_pairs())
    endpoints = (-P.extension, ZERO, P.rotor_fold)
    angles = sorted(set(endpoints).union(range(-60, 181, 10)))
    for torque, poses in ((1, angles), (30, endpoints)):
        _, cases = rotor.boundary(d, grid, one_sided_nm=torque, poses=poses)
        prefix = f"{torque}Nm "
        loads.update({prefix + k: v for k, v in cases.items()})
        pairs.extend(
            (f"{prefix}drive {a:g} -1", f"{prefix}drive {a:g} 1") for a in poses
        )
    grid.setup(fixture, loads)
    all_cases = grid.assess(pairs, layers.stiffness(grid, profile))
    for name, metrics in all_cases.items():
        if name.startswith("30Nm "):
            low = all_cases["1Nm " + name[5:]]
            for metric, value in metrics.items():
                factor = 900 if metric == "work" else 30
                np.testing.assert_allclose(
                    low[metric] * factor, value, rtol=1e-6, atol=1e-8
                )
    return all_cases


def analyze(root):
    folder = root / "trio-rotor"
    data = json.loads((folder / "topology.json").read_text())
    selected = data["selected"]
    row = data["records"][selected]
    profile = Print(**data["profile"])
    d = replace(rotor.offset_drive(drive.select()), outlet_length=row["outlet_length"])
    study, *_ = rotor.recipe(rebuild_fork=False)
    part = study.reconstruct(root / "trio.rotor", selected - 1)
    if (
        assembly.orient("drum", part).export(file_type="stl")
        != (folder / "drum.stl").read_bytes()
    ):
        raise ValueError("Reconstruction differs from the exported drum")
    layers = Layers(part, profile)
    np.testing.assert_allclose(layers.estimate(profile)["grams"], row["grams"])
    meshes = {}
    for pitch in (*P.rotor_meshes, 2.3):
        cases = solve(part, profile, layers, d, pitch)
        for name, metrics in row["meshes"].get(str(pitch), {}).items():
            for metric, value in metrics.items():
                np.testing.assert_allclose(
                    cases[name][metric], value, rtol=1e-6, atol=1e-8
                )
        meshes[str(pitch)] = cases
        print(f"Checked {pitch:g} mm grid", flush=True)
    return {
        "radius_mm": 2 * d.r,
        "grams": row["grams"],
        "profile": data["profile"],
        "meshes": meshes,
    }


def sweep(data):
    """The entire one-sided load vector scales with torque, including the tube reaction."""
    arm = data["radius_mm"] * LBF / 1000
    # Also include the previous levels interpreted as mean strand forces.
    levels = {2, 5, 10, 15, 20, 25, 30}
    levels.update(arm * n * factor for n in (9, 20, 40, 60, 90) for factor in (1, 2))
    for pitch, cases in data["meshes"].items():
        for torque in sorted(levels):
            row = {
                "elbow_Nm": torque,
                "tight_lbf": torque / arm,
                "return_lbf": 0,
                "mesh_mm": float(pitch),
            }
            for metric in (
                "deflection",
                "peak",
                "p95",
                "alternating",
                "peel",
                "layer_shear",
                "z_amplitude",
                "shear_amplitude",
            ):
                row[metric] = torque * rotor.worst(cases, metric, "1Nm ")
            yield row


def export(folder, data):
    folder.mkdir(parents=True, exist_ok=True)
    rows = list(sweep(data))
    with (folder / "sweep.csv").open("w") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (folder / "cases.json").write_text(json.dumps(data, indent=2))
    for metric, unit, title in (
        ("peak", "MPa", "Peak von Mises stress"),
        ("deflection", "mm", "Maximum rotor displacement"),
        ("alternating", "MPa", "Alternating stress under reversal"),
    ):
        series = []
        for pitch in data["meshes"]:
            samples = [r for r in rows if r["mesh_mm"] == float(pitch)]
            series.append(
                {
                    "name": f"{pitch} mm grid",
                    "x": [0] + [r["elbow_Nm"] for r in samples],
                    "y": [0] + [r[metric] for r in samples],
                }
            )
        plot = {
            "title": f"{title} · one strand slack",
            "kind": "line",
            "x": {"label": "Elbow torque (Nm)"},
            "y": {"label": unit},
            "series": series,
        }
        (folder / f"{metric}.plot.json").write_text(json.dumps(plot, indent=2))


if __name__ == "__main__":
    export(Path("build/torque"), analyze(Path("build")))
