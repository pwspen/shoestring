"""Horizontal bench assembly with a shortened tube and a motor envelope."""

from math import pi

import trimesh

from robot.arm import spec
from robot.arm.bench_cad import Part


def assembly(path, parts: list[Part], motor, face: float):
    scene = trimesh.Scene()
    charcoal = "#34435b"
    orange = "#f78a38"
    teal = "#11877e"
    silver = "#becadb"

    def place(label, mesh, color, centre, axis=None):
        if axis:
            mesh.apply_transform(trimesh.transformations.rotation_matrix(pi / 2, axis))
        mesh.apply_translation(centre)
        mesh.visual.face_colors = trimesh.visual.color.hex_to_rgba(color)
        scene.add_geometry(mesh, node_name=label)

    diameter, length = (v * 1000 for v in motor.housing)
    boss, height = (v * 1000 for v in motor.boss)
    rear = face - height - length
    place(
        "Housing",
        trimesh.creation.cylinder(diameter / 2, length, sections=96),
        charcoal,
        (0, 0, rear + length / 2),
    )
    place(
        "Flange",
        trimesh.creation.cylinder(boss / 2, height, sections=96),
        silver,
        (0, 0, face - height / 2),
    )
    tube = spec.load().tube
    radius = tube.outer * 500
    place(
        "Tube",
        trimesh.creation.annulus(
            radius - tube.wall * 1000, radius, height=330, sections=128
        ),
        silver,
        (100, 0, 0),
        (0, 1, 0),
    )
    for part in parts:
        mesh = part.mesh()
        if part.name == "stand":
            mesh.apply_transform(trimesh.transformations.rotation_matrix(pi, (0, 1, 0)))
            place(part.name, mesh, charcoal, (0, 0, rear))
        elif part.name.startswith("tie-"):
            place(part.name, mesh, orange, (230, 0, 0), (1, 0, 0))
        else:
            place(part.name, mesh, teal, (0, 0, 0))
    # glTF is in metres with Y up.
    scene.apply_scale(0.001)
    scene.export(path)
