"""Build the standalone wrist bench, its removable prototype and print pack."""

import csv
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import trimesh

from robot.arm.winch import mesh
from robot.arm.wrist_rig import assembly, cassette, route


def print_parts(frame, fixed, moving):
    for name in ("tower", "backer", "deck"):
        yield name, frame[name]
    yield "saddle", fixed["saddle"].rotate((0, -90, 0))
    yield "cheek", fixed["front"].rotate((90, 0, 0))
    yield "slider", moving["slider"].rotate((0, -90, 0))
    yield "rim", cassette.rim()
    yield "collar", cassette.collar()


def write(folder, hall=None, spring=None):
    hall = hall or cassette.Hall()
    spring = spring or route.Spring()
    hall.check()
    frame = assembly.frame()
    fixed = dict(cassette.fixed(hall))
    moving = dict(cassette.moving(hall))
    parts = frame, assembly.mounts(), fixed, moving, spring
    gap = assembly.check(*parts)
    print(
        f"Beam clearance {gap:.3f} mm. Checked 0–{route.STROKE} mm at 0.25 mm intervals."
    )
    folder.mkdir(parents=True, exist_ok=True)
    archive = folder / "wrist-rig.zip"
    with ZipFile(archive, "w", ZIP_DEFLATED) as pack:
        for name, solid in print_parts(frame, fixed, moving):
            model = mesh(name, solid)
            model.apply_translation(-model.bounds[0])
            file = folder / f"{name}.stl"
            model.export(file)
            check = trimesh.load_mesh(file)
            if not check.is_volume or check.body_count != 1:
                raise ValueError(f"Invalid STL {name}")
            pack.write(file, file.name)
        for name in ("assembly", "cutaway", "bare"):
            file = folder / f"{name}.glb"
            assembly.scene(*parts, view=name).export(file)
            pack.write(file, file.name)
        table = folder / "calibration.csv"
        with table.open("w", newline="") as out:
            rows = csv.writer(out)
            rows.writerow(
                [
                    "inward_mm",
                    "spring_mm",
                    "spring_N",
                    "spring_N_per_line_N",
                    "line_N",
                    "payout_mm",
                ]
            )
            for i in range(route.STROKE * 4 + 1):
                rows.writerow([f"{v:.5f}" for v in route.calibration(i / 4, spring)])
        pack.write(table, table.name)
        pack.write("hardware/wrist-rig.md", "wrist-rig.md")
    return archive


if __name__ == "__main__":
    print(write(Path("build/wrist-rig")))
