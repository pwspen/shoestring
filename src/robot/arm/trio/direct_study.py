"""Fit checks for the installed printed Trio spring pair. No powered tests."""

import csv
from math import radians
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np
import trimesh
from manifold3d import Manifold as M
from manifold3d import Mesh

from .. import balance, integrated, spec
from ..split import check
from . import assembly, direct


def travel(arm):
    slide, _ = balance.slides(arm)
    s = slide.spring.stock
    low, high = arm.joints[1].range
    for angle in np.unique(np.r_[np.arange(low, high), high, 0, 90]):
        pull = slide.pull(radians(angle))
        extension = pull.length - s.free
        force = pull.tension / 2
        stiff = s.initial + s.rate * (1 + s.rate_fraction) * (
            extension + s.free_tolerance
        )
        soft = s.initial + s.rate * (1 - s.rate_fraction) * (
            extension - s.free_tolerance
        )
        if (
            extension <= s.free_tolerance
            or pull.length > s.max_length
            or stiff > s.max_load
        ):
            raise ValueError(f"Spring outside stock limits at {angle} degrees")
        yield {
            "lift_deg": angle,
            "length_mm": pull.length * 1000,
            "each_N": force,
            "soft_N": soft,
            "stiff_N": stiff,
            "assistance_Nm": pull.torque,
            "soft_Nm": pull.torque * soft / force,
            "stiff_Nm": pull.torque * stiff / force,
        }


def fit(arm):
    """Separate shoulder and elbow sweeps. All gaps in metres, capped at 10 mm."""
    bodies, hinges, _ = integrated.cad_assembly(arm)
    moving = []
    fixed = []
    for group, name, shape in [*direct.prints(arm), *direct.hardware(arm.trio.direct)]:
        (fixed if group == "turret" else moving).append((name, shape.scale(0.001)))
    frame0 = check.frames(arm, hinges)
    collar = check.transform(moving, frame0["upper_arm"])
    distal = {k: check.shapes(bodies[k]) for k in ("bank", "forearm", "carrier")}
    result = {}

    def record(key, left, right, angle):
        gap, a, b = check.gap(left, right, 0.010)
        row = (round(gap * 1000, 4), a, b, float(angle))
        result[key] = min(result.get(key, row), row)

    lo, hi = arm.joints[2].range
    for fold in np.unique(np.r_[np.arange(lo, hi), hi, 0, 180]):
        pose = check.frames(arm, hinges, fold=fold)
        for name, parts in distal.items():
            record(name, collar, check.transform(parts, pose[name]), fold)
        # Only the two straight strands cross the clamp station.
        route = integrated.route(arm, fold)
        for j in np.flatnonzero(np.linalg.norm(np.diff(route, axis=0), axis=1) > 0.1):
            a, b = route[j : j + 2]
            axis = b - a
            length = np.linalg.norm(axis)
            align = trimesh.geometry.align_vectors([0, 0, 1], axis)
            align[:3, 3] = a
            cord = M.cylinder(
                length, integrated.drive(arm).cord / 2000, quality=32
            ).transform(align[:3])
            record("tendon", moving, [("strand", cord)], fold)
    for name in ("lift bridge", "elbow bridge"):
        vertices = integrated.archive()[name] @ integrated.UPRIGHT.T
        obj = M(
            Mesh(
                vertices.astype("f", order="C"),
                integrated.archive()[name + "_faces"].astype("I"),
            )
        )
        record(name, fixed, [(name, obj)], 0)
    p = arm.trio.direct
    spring = direct.STOCK.extensions[p.part]
    for row in travel(arm):
        lift = row["lift_deg"]
        angle = radians(lift)
        end = p.radius * np.array([np.cos(angle), 0, np.sin(angle)])
        start = np.array([0, 0, p.post])
        axis = end - start
        length = np.linalg.norm(axis)
        align = trimesh.geometry.align_vectors([0, 0, 1], axis)
        swung = [(n, s.rotate((0, -lift, 0))) for n, s in moving]
        for side in (-1, 1):
            align[:3, 3] = (
                start + p.hook * axis / length + [0, side * p.lane, 0]
            ) / 1000
            coil = M.cylinder(
                (length - 2 * p.hook) / 1000, spring.outer / 2, quality=48
            ).transform(align[:3])
            record("coil", fixed + swung, [("coil", coil)], lift)
    return result


def build(folder):
    arm = spec.active()
    folder.mkdir(parents=True, exist_ok=True)
    files = []
    for _, name, shape in direct.prints(arm):
        obj = assembly.mesh(shape)
        obj.apply_translation(-obj.bounds[0])
        path = folder / (name.replace(" ", "_") + ".stl")
        obj.export(path)
        files.append(path)
    rows = list(travel(arm))
    path = folder / "travel.csv"
    with path.open("w", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    files.append(path)
    report = folder / "HOLD.txt"
    gaps = fit(arm)
    report.write_text(
        "HOLD fabrication, spring loading and powered use. See hardware/trio.md.\n"
        "Sampled gaps in mm capped at 10, part pair and angle in degrees.\n"
        + "".join(f"{k}: {v}\n" for k, v in gaps.items())
    )
    print(report.read_text())
    files.append(report)
    glb = folder / "assembly.glb"
    integrated.export(arm, glb)
    files.append(glb)
    with ZipFile(folder / "trio-springs.zip", "w", ZIP_DEFLATED) as archive:
        for f in files:
            archive.write(f, f.name)


if __name__ == "__main__":
    build(Path("build/trio-springs"))
