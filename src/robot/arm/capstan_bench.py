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
from robot.arm.bench_axle import AXLE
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
        ("drum-two-line", drive.drum(True)),
        ("pinion-two-line", drive.pinion(True)),
        ("bearing-gauge", mount.bearing_gauge()),
        ("shaft-gauge", mount.shaft_gauge()),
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


def line(two_line=False):
    points = []
    runs = [(1, 2, D), (1, 1, 0), (-1, 2, D)]
    if two_line:
        runs.insert(2, (-1, 1, 0))
    segments = []
    for side, index, x in runs:
        if two_line and index == 1 and side == -1:
            segments.extend(itertools.pairwise(points))
            points = []
        path = drive.Track(side, index, two_line)
        count = path.turns(0) * (2 if index == 1 and not two_line else 1)
        turns = np.linspace(count, 0, int(100 * count) + 1)
        if (index == 1 and side == 1) or (index == 2 and side == -1):
            turns = turns[::-1]
        a, z = path.point(turns)
        points.extend(
            np.column_stack([x + path.radius * np.cos(a), path.radius * np.sin(a), z])
        )
    segments.extend(itertools.pairwise(points))
    return trimesh.util.concatenate(
        [
            trimesh.creation.cylinder(drive.LINE / 2, segment=[a, b], sections=10)
            for a, b in segments
        ]
    )


def assembly(parts, two_line=False):
    scene = trimesh.Scene()

    def add(name, mesh, color, xyz=(D, 0, 0), rotation=None):
        mesh = mesh.copy()
        if rotation:
            mesh.apply_transform(
                trimesh.transformations.rotation_matrix(pi / 2, rotation)
            )
        mesh.apply_translation(xyz)
        mesh.visual.face_colors = trimesh.visual.color.hex_to_rgba(color)
        scene.add_geometry(mesh, node_name=name, geom_name=name)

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
    suffix = "-two-line" if two_line else ""
    add("pinion", parts["pinion" + suffix], GOLD, (0, 0, 0))
    for name, color in [("drum" + suffix, TEAL), ("cap", TEAL), ("support", DARK)]:
        add(name, parts[name], color)
    add("cord", line(two_line), "#fcdf60", (0, 0, 0))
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
    cylinder(
        "4138N79 fixed shaft",
        AXLE.diameter / 2,
        AXLE.length,
        drive.SHAFT_END - AXLE.length,
    )

    def ring(name, outer, width, z):
        mesh = trimesh.creation.annulus(
            AXLE.diameter / 2, outer / 2, height=width, sections=96
        )
        add(name, mesh, METAL, (D, 0, z + width / 2))

    for i, z in enumerate((drive.REAR, drive.FACE - AXLE.width)):
        ring(f"608 {i}", AXLE.bearing, AXLE.width, z)
    for i, z in enumerate((drive.REAR - AXLE.spacer, drive.FACE)):
        add(f"spacer {i}", parts["spacer"], GOLD, (D, 0, z))
    ring("shaft collar", AXLE.collar_od, AXLE.collar, drive.COLLAR_START)
    for i, z in enumerate(AXLE.screws):
        add(
            f"pinch screw {i}",
            trimesh.creation.cylinder(2, 30),
            METAL,
            (D + 3, AXLE.screw_height, z),
            (0, 1, 0),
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


def cutaway(scene):
    """Look along +X toward the collar keyway and both race shoulders."""
    view = trimesh.Scene()
    # Take a small window through the hub, retaining the far half.
    window = trimesh.creation.box((0.04, 0.065, 0.13))
    window.apply_translation((D / 1000 + 0.02, 0, 0.01))
    for name, color in [
        ("support", DARK),
        ("drum", TEAL),
        ("4138N79 fixed shaft", "#657c94"),
        ("608 0", METAL),
        ("608 1", METAL),
        ("spacer 0", GOLD),
        ("spacer 1", GOLD),
        ("shaft collar", "#ee6948"),
        ("lever", METAL),
    ]:
        mesh = scene.geometry[name].copy()
        mesh.apply_transform(scene.graph[name][0])
        section = mesh.intersection(window, engine="manifold")
        if not section.is_volume:
            raise ValueError(f"Missing axle section for {name}")
        section.apply_translation((-D / 1000, 0, 0))
        section.apply_transform(
            trimesh.transformations.rotation_matrix(pi / 2, (0, 1, 0))
        )
        section.visual.face_colors = trimesh.visual.color.hex_to_rgba(color)
        view.add_geometry(section, node_name=name)
    return view


def write(folder):
    folder.mkdir(parents=True, exist_ok=True)
    archive = folder / "capstan-bench.zip"
    parts = dict(models())

    with ZipFile(archive, "w", ZIP_DEFLATED) as pack:
        for two_line, filename in [
            (False, "assembly.glb"),
            (True, "assembly-two-line.glb"),
        ]:
            scene = assembly(parts, two_line)
            if not two_line:
                cutaway(scene).export(folder / "axle-section.glb")
                pack.write(folder / "axle-section.glb", "axle-section.glb")
            scene.export(folder / filename)
            pack.write(folder / filename, filename)
        for name, mesh in parts.items():
            if name in ("support", "shaft-gauge"):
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
        for doc in ("bench", "capstan-bench"):
            pack.write(f"hardware/{doc}.md", f"{doc}.md")
    return archive


if __name__ == "__main__":
    print(write(Path("build/capstan-bench")))
