"""Build the independent 2:1 bench print pack and assembled glTF."""

import itertools
from math import cos, pi, sin
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np
import trimesh

from robot.arm import bench
from robot.arm import bench_drive as drive
from robot.arm import bench_support as mount
from robot.arm.bench_cad import Part

D = drive.DISTANCE
Z = drive.AXIS
DARK = "#34435b"
METAL = "#bbc7d4"
TEAL = "#12877e"
GOLD = "#ffa62e"


def models():
    for name, solid in [
        ("pinion", drive.pinion()),
        ("drum", drive.drum()),
        ("cap", drive.clamp(True)),
        ("support", mount.support()),
        ("spacer", mount.spacer()),
        ("lug", mount.lug()),
        *((f"stop-{d}", mount.sleeve(d)) for d in mount.SLEEVES),
    ]:
        part = Part(name)
        part.solid = solid
        yield name, part.mesh()
    base = bench.clamp("tie-base", bench.TIE, -1)
    # Open the original hex recesses to the short end of the clamp.
    for side in (-1, 1):
        base.solid -= drive.box(
            -5,
            side * bench.SIDE,
            -bench.EAR - 1,
            10,
            bench.BOLT.nut[0] * 1000 + 0.35,
            4,
        )
    for part in (base, bench.clamp("tie-eye", bench.TIE, 1, eye=True), bench.stand()):
        yield part.name, part.mesh()


def line():
    points = []
    for side, index, x in [(1, 2, D), (1, 1, 0), (-1, 2, D)]:
        path = drive.Track(side, index)
        count = path.turns(0) * (2 if index == 1 else 1)
        turns = np.linspace(count, 0, int(100 * count) + 1)
        if index == 1 or side == -1:
            turns = turns[::-1]
        a, z = path.point(turns)
        points.extend(
            np.column_stack([x + path.radius * np.cos(a), path.radius * np.sin(a), z])
        )
    return trimesh.util.concatenate(
        [
            trimesh.creation.cylinder(drive.LINE / 2, segment=[a, b], sections=10)
            for a, b in itertools.pairwise(points)
        ]
    )


def assembly(parts):
    scene = trimesh.Scene()

    def add(name, mesh, color, xyz=(D, 0, 0), rotation=None):
        mesh = mesh.copy()
        if rotation:
            mesh.apply_transform(
                trimesh.transformations.rotation_matrix(pi / 2, rotation)
            )
        mesh.apply_translation(xyz)
        mesh.visual.face_colors = trimesh.visual.color.hex_to_rgba(color)
        scene.add_geometry(mesh, node_name=name)

    def cylinder(name, r, h, z, x=D, y=0, color=METAL):
        add(
            name, trimesh.creation.cylinder(r, h, sections=96), color, (x, y, z + h / 2)
        )

    diameter, length = np.multiply(bench.MOTOR.housing, 1000)
    boss, height = np.multiply(bench.MOTOR.boss, 1000)
    rear = -length - height
    cylinder("motor", diameter / 2, length, rear, 0, color=DARK)
    cylinder("flange", boss / 2, height, -height, 0)
    stand = parts["stand"].copy()
    stand.apply_transform(trimesh.transformations.rotation_matrix(pi, (0, 1, 0)))
    add("stand", stand, DARK, (0, 0, rear))
    add("pinion", parts["pinion"], GOLD, (0, 0, 0))
    for name, color in [("drum", TEAL), ("cap", TEAL), ("support", DARK)]:
        add(name, parts[name], color)
    add("cord", line(), "#fcdf60", (0, 0, 0))
    for side in (-1, 1):
        add(
            f"lug {side}",
            parts["lug"],
            GOLD,
            (
                D + side * mount.STOP * cos(pi / 9),
                mount.STOP * sin(pi / 9),
                drive.REAR - 7,
            ),
        )
    for i in range(2):
        cylinder(
            f"625 {i}",
            mount.BEARING.outer * 500,
            mount.WIDTH,
            drive.REAR - mount.SPACER - (i + 1) * mount.WIDTH,
        )
        add(
            f"spacer {i}",
            parts["spacer"],
            GOLD,
            (D, 0, drive.REAR - mount.SPACER - i * (mount.SHOULDER - mount.SPACER)),
        )
    cylinder(
        "axle head",
        mount.BOLT.head[0] * 500,
        mount.BOLT.head[1] * 1000,
        drive.REAR - mount.SHOULDER - mount.BOLT.head[1] * 1000,
    )
    add("stop", parts["stop-11"], GOLD, (D, -mount.STOP, -1))
    tube = bench.spec.load().tube
    add(
        "lever",
        trimesh.creation.annulus(
            (tube.outer / 2 - tube.wall) * 1000,
            tube.outer * 500,
            height=330,
            sections=96,
        ),
        METAL,
        (D, -130, Z),
        (1, 0, 0),
    )
    for name in ("tie-eye", "tie-base"):
        add(name, parts[name], GOLD, (D, -260, Z), (0, 0, 1))
    scene.apply_scale(0.001)
    return scene


def write(folder):
    folder.mkdir(parents=True, exist_ok=True)
    archive = folder / "capstan-bench.zip"
    parts = dict(models())
    assembly(parts).export(folder / "assembly.glb")
    with ZipFile(archive, "w", ZIP_DEFLATED) as pack:
        for name, mesh in parts.items():
            if name == "support":
                mesh.apply_transform(
                    trimesh.transformations.rotation_matrix(pi / 2, (1, 0, 0))
                )
            elif name == "cap" or name.startswith("tie-"):
                mesh.apply_transform(
                    trimesh.transformations.rotation_matrix(
                        -pi / 2, (0, 1, 0) if name != "cap" else (1, 0, 0)
                    )
                )
            mesh.apply_translation(-mesh.bounds[0])
            path = folder / f"{name}.stl"
            mesh.export(path)
            check = trimesh.load_mesh(path)
            if not check.is_volume or check.body_count != 1:
                raise ValueError(f"Invalid STL {name}")
            pack.write(path, path.name)
        pack.write(folder / "assembly.glb", "assembly.glb")
        for doc in ("bench", "capstan-bench"):
            pack.write(f"hardware/{doc}.md", f"{doc}.md")
    return archive


if __name__ == "__main__":
    print(write(Path("build/capstan-bench")))
