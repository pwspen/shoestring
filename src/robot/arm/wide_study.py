"""Compare the default wrist against the 45° reference without changing the BOM."""

import csv
import math
from pathlib import Path

import numpy as np

from robot.arm import sheet, spec, wide_wrist, wrist_inertia, wrist_study


def sample(screen, p, d):
    arm = screen.arm
    path = wide_wrist.route(arm, p, d)
    fixed, limit, loads = wide_wrist.capacity(arm, path)
    half, inner, outer = arm.wide_wrist.bar_span
    # Cheeks cover both ends of A, only the outer ends of B and C.
    wall = arm.tripod.web
    spans = np.array(
        [[-half + wall, half - wall], [inner, outer - wall], [-outer + wall, -inner]]
    )
    edge = math.inf
    for i, points in enumerate(path.paths(arm.tripod.cord_bend)):
        if path.wrap[i] > 0:
            # Points on a developed helix are monotone along the cylinder.
            ends = points[-2, 1], path.leave[i, 1]
            edge = min(edge, min(ends) - spans[i, 0], spans[i, 1] - max(ends))
    return dict(
        pitch=math.degrees(p),
        side=math.degrees(d),
        fixed_Nm=fixed,
        available_Nm=limit,
        total_N=sum(loads),
        lip_deg=arm.wide_wrist.flare - math.degrees(max(path.turn)),
        edge_mm=1000 * (edge - arm.tendon.line / 2) if math.isfinite(edge) else None,
        **wrist_study.workload(arm, p, d),
        **screen.gaps(p, d),
    )


def run(folder):
    original = spec.load(wide=False)
    arm = spec.load()
    w = arm.wide_wrist
    screen = wrist_study.Screen(arm)
    bare = wrist_study.export(screen, folder)
    (folder / "swivels.csv").unlink(missing_ok=True)
    for name, angle, az in (
        ("straight", 0, 0),
        ("up", w.pitch, 0),
        ("down", w.pitch, 180),
        ("side", w.side, 90),
    ):
        wrist_study.view(screen, folder / (name + ".glb"), angle, az)
    plate = next(s.sheet.sheet for s in screen.bodies["hand"] if s.name == "anchor")
    (folder / "trial_anchor.dxf").write_text(sheet.dxf(plate))
    wrist_study.check_mount(bare)
    wrist_study.check_change(screen, bare)
    print("Closed-hand removal clear. Fixed feed gap mm", screen.fixed_gap())
    baseline = wrist_study.Screen(original)
    print("Distal inertia kg m²", *wrist_inertia.AXES)
    for name, model in (("45° reference", baseline), ("wide", screen)):
        print(name, "g", wrist_study.properties(model, True)[0])
        for pose in [(0, 0, 0), (0, 0, 50), (30, 15, 0)]:
            print(pose, wrist_inertia.measure(model, pose))
    for pitch in (-w.pitch, w.pitch):
        direct = wide_wrist.route(arm, math.radians(pitch), 0, bars=False)
        print("Without bars, pitch arms mm", pitch, -1000 * direct.jac[:, 0])
    rows = [sample(screen, p, d) for p, d in wide_wrist.poses(w, 20)]
    with (folder / "sweep.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    for key in rows[0]:
        values = [row[key] for row in rows if row[key] is not None]
        print(f"{key} {min(values):.6g} … {max(values):.6g}")
    for row in rows:
        # Allow floating point roundoff when the preload is selected
        # to meet the torque threshold exactly.
        wrist_study.verify(
            arm.tripod,
            {
                key: round(value, 12) if key == "torque" else value
                for key, value in row.items()
                if value is not None and key not in ("pitch", "side", "fixed_Nm")
            },
        )
        if row["yokes_mm"] <= 0:
            raise spec.SpecError("universal joint yokes touch")


if __name__ == "__main__":
    run(Path("build/wide-wrist"))
