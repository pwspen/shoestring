"""Stationary elbow support. Origin at shaft, tube extends toward negative X."""

import json
from functools import cache
from pathlib import Path

import numpy as np
from manifold3d import Manifold as M

from robot.arm import bench
from robot.arm.fea.printing import Print
from robot.arm.fea.volume import Study

from . import links
from .layout import AXLE, L, P, bolt_y, box, pin


def profile():
    return Print(
        P.rotor_walls,
        P.rotor_width,
        P.rotor_skins,
        P.rotor_layer,
        P.rotor_infill,
        P.rotor_density,
        P.rotor_z_ratio,
        P.rotor_shear_ratio,
        P.rotor_gyroid_power,
    )


def trim(body):
    end = P.support_seat + P.socket
    body -= links.along(-end - 1, 0, bench.BORE / 2, P.socket + 1)
    body -= links.along(-P.support_seat - 1, 0, P.fork_throat, P.fork_lip + 1)
    body -= box(-end + P.socket / 2, -19, -1, P.socket + 2, 38, 2)
    # Open the entire throat up to the seating plane, including the fork crotch.
    body -= box(
        -P.support_seat + P.fork_lip + 50, 0, -links.FRONT, 100, 100, 2 * links.FRONT
    )
    body -= pin(0, 0, -30, AXLE.bore, 60)
    body -= box(14, 0, -30, 28, 1.6, 60)
    for z in links.SCREWS:
        body -= bolt_y(17, z, 40)
        for side in (-1, 1):
            body -= (
                pin(0, 0, 9, 5.7, 40).rotate((-90 * side, 0, 0)).translate((17, 0, z))
            )
    for station in links.STATIONS:
        x = -P.support_seat - station
        body -= pin(x, -links.PINCH, -30, 2.25, 60)
        for z in (-30, 9):
            body -= pin(x, -links.PINCH, z, 5.7, 21)
    return body


def domain():
    start = P.support_seat
    end = start + P.socket
    # Both jaws have identical, uninterrupted shaft seats and pinch lands.
    jaw = pin(0, 0, links.FRONT, 10, P.fork_wall)
    jaw = M.batch_hull([jaw, box(17, 0, links.FRONT, 10, 18, P.fork_wall)])
    half = M.batch_hull(
        [
            pin(0, 0, links.FRONT, 14, P.fork_wall),
            box(17, 0, links.FRONT, 13, 18, P.fork_wall),
        ]
    )
    root = pin(-start - 2, 0, links.FRONT, 23, P.fork_wall)
    plate = M.batch_hull([half, root])
    tube = links.along(-end, 0, bench.BORE / 2 + 2.8, P.socket + P.fork_lip)
    pads = [pin(-start - x, -links.PINCH, -9, 7, 18) for x in links.STATIONS]
    required = trim(tube + M.batch_hull(pads) + jaw + jaw.mirror((0, 0, 1)))
    sleeve = links.along(-end, 0, 25, P.socket + P.fork_lip)
    body = M.batch_hull([sleeve, *pads]) + plate + plate.mirror((0, 0, 1))
    return required, trim(body)


def blend(field, origin, step):
    i, j, k = np.ogrid[tuple(slice(n) for n in field.shape)]
    x, y, z = origin[0] + i * step, origin[1] + j * step, np.abs(origin[2] + k * step)

    def union(a, b):
        return np.maximum(a, b) + np.maximum(0, P.rotor_blend - np.abs(a - b)) ** 2 / (
            4 * P.rotor_blend
        )

    # Blend the optimized ribs into a minimum continuous shell and shaft lands.
    sleeve = np.minimum(
        bench.BORE / 2 + 3.6 - np.hypot(y, z), -x - P.support_seat + P.fork_lip
    )
    rail = np.minimum(
        np.minimum(11 - z, -y + 2 - links.PINCH),
        np.minimum(x + P.support_seat + P.socket - 4, -x - P.support_seat - 4),
    )
    return union(field, union(sleeve, rail))


def boundary(g):
    from .drive import select

    drum_diameter = 4 * select().r
    x, y, z = g.xyz.T
    fixed = (x < -P.support_seat - 2) & (
        np.abs(np.hypot(y, z) - bench.BORE / 2) < g.pitch * 0.8
    )
    loads = {}
    for case in ("drive", "vertical", "lateral"):
        for sign in (-1, 1):
            f = g.load()
            for side in (-1, 1):
                h = side * np.mean(np.abs(links.SCREWS))
                # Resolve the bending moment into opposite radial reactions.
                lever = sign * P.gravity * L / (2 * h) if case == "lateral" else 0
                force = [
                    -P.pretension + lever,
                    sign
                    * (
                        P.torque / drum_diameter
                        if case == "drive"
                        else P.gravity / 2
                        if case == "vertical"
                        else 0
                    ),
                    sign * P.gravity / 2 if case == "lateral" else 0,
                ]
                g.apply(f, [0, 0, h], force, 8)
            loads[f"{case} {sign}"] = f
    return fixed[:, None], loads


def recipe():
    from .assembly import orient

    required, stock = domain()
    pairs = tuple(
        (f"{name} -1", f"{name} 1") for name in ("drive", "vertical", "lateral")
    )

    def score(row, base):
        def worst(cases, pair, metric):
            return max(cases[name][metric] for name in pair)

        ratios = []
        for metric in ("deflection", "alternating"):
            for pair in pairs:
                ratios.append(
                    max(
                        worst(c, pair, metric) / worst(base["meshes"][h], pair, metric)
                        for h, c in row["meshes"].items()
                    )
                )
        return 0.9 * np.mean(ratios) + 0.1 * row["grams"] / base["grams"]

    def validate(body, row, base):
        row["print_xyz_mm"] = orient("support", body).extents.tolist()
        screen = row["print"]
        if (
            screen["isolated_core"] > 2
            or screen["trapped"] > 1
            or screen["inaccessible"] > 20
        ):
            return "Disconnected or trapped regions"
        for h, c in row["meshes"].items():
            for name, load in c.items():
                if load["work"] > P.work_ratio * base["meshes"][h][name]["work"]:
                    return f"{name} compliance at {h}"
        return ""

    def export(body, analysis):
        orient("support", body).export("build/trio.fork/support.stl")

    study = Study(
        required,
        stock,
        boundary,
        P.young,
        P.poisson,
        P.fork_targets,
        pitch=3.6,
        radius=P.rotor_filter,
        steps=P.rotor_steps,
        mirror_z=True,
        sharpening=P.rotor_sharpen,
        material=profile(),
        blend=blend,
        reversals=pairs,
        score=score,
        prune_cells=10,
    )
    return study, stock, (2.9, 2.5), validate, export


@cache
def solution(*, rebuild=True):
    """Solve once per process. Only replay saved stages for unchanged inputs."""
    folder = Path("build/trio.fork")
    study, ref, pitches, validate, export = recipe()
    path = folder / "result.json"
    if rebuild:
        study.optimize(folder)
        part, analysis = study.compare(folder, ref, pitches, validate)
        path.write_text(json.dumps(analysis, indent=2))
        export(part, analysis)
    else:
        analysis = json.loads(path.read_text())
        part = study.reconstruct(folder, analysis["selected"] - 1)
    return part, analysis


def report(analysis):
    yield "## Stationary fork"
    yield ""
    yield "Opposed shaft loads with 80 N total tendon pull, drive reversal, vertical load and lateral tip moment. See fork.json and trio.md for the fixture and material assumptions. Compare maximum nodal motion and element-center reversal amplitudes. These are screening results."
    yield ""
    yield "| Target | g | Mesh mm | Motion mm | Alternating MPa | Z amplitude MPa | Shear amplitude MPa | Result |"
    yield "|---|---:|---:|---:|---:|---:|---:|---|"
    for i, row in enumerate(analysis["records"]):
        name = f"{row['target']:.0%}" if i else "Full stock"
        status = (
            "Selected"
            if i == analysis["selected"]
            else row.get("reject") or ("Pass" if i else "Reference")
        )
        for h, cases in row.get("meshes", {}).items():
            metrics = [
                max(c[k] for c in cases.values())
                for k in ("deflection", "alternating", "z_amplitude", "shear_amplitude")
            ]
            yield (
                f"| {name} | {row['grams']:.1f} | {h} | "
                + " | ".join(f"{v:.3f}" for v in metrics)
                + f" | {status} |"
            )
    yield ""
