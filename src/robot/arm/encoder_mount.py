"""Rear MT6701 carrier, in mm. Print the outer face down, feet toward the motor."""

import json
from itertools import product
from pathlib import Path

import trimesh

from robot.arm import catalog
from robot.arm.bench_cad import Part

WEB = 2.4
LAND = 0.6
STEPS = (2.4, 3.2)


def carrier(step: float, offset: float = 0) -> Part:
    stock = catalog.load()
    pitch = stock.motors["gim8108"].encoder_posts
    assert pitch is not None
    outer, inner = pitch * 500, stock.mt6701_pitch * 500
    hole = stock.bolts["m2"].clearance * 1000
    part = Part(f"MT6701-{step:g}", offset)
    # Round the four corners and leave channels between the arms on every side.
    edge = outer + 4
    part.box("spine", (-outer, -edge, 0), (2 * outer, 2 * edge, WEB))
    part.box("cross", (-edge, -outer, 0), (2 * edge, 2 * outer, WEB))
    for i, (x, y) in enumerate(product((-outer, outer), repeat=2)):
        part.round(f"corner {i}", (x, y, 0), 8, WEB, cut=False)
    for i, (x, y) in enumerate(((1, 0), (-1, 0), (0, 1), (0, -1))):
        part.round(f"wire exit {i}", (21 * x, 21 * y, -1), 24, WEB + 2)
    part.round("back access", (0, 0, -1), 12, WEB + 2)
    for label, radius, diameter, height in (
        ("PCB", inner, 5, LAND),
        ("post", outer, 6.4, LAND + step),
    ):
        for i, (x, y) in enumerate(product((-radius, radius), repeat=2)):
            part.round(
                f"{label} land {i}",
                (x, y, WEB - 0.2),
                diameter,
                height + 0.2,
                cut=False,
            )
            part.round(f"{label} bore {i}", (x, y, -1), hole, WEB + height + 2)
    return part


def write(folder: Path):
    folder.mkdir(exist_ok=True, parents=True)
    commands = []
    meshes = []
    for step, x in zip(STEPS, (-23, 23), strict=True):
        part = carrier(step, x)
        commands.extend(part.commands)
        mesh = part.mesh()
        mesh.export(folder / f"{part.name}.stl")
        meshes.append(mesh.apply_translation((90 + x, 90, 0)))
    (folder / "mount.json").write_text(
        json.dumps({"commands": commands}, indent=1) + "\n"
    )
    path = folder / "MT6701.stl"
    trimesh.util.concatenate(meshes).export(path)
    return path


if __name__ == "__main__":
    print(write(Path("build/encoder")))
