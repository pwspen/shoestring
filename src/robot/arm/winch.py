"""Two-piece C047 horizontal load-cell fixture, dimensions in mm."""

import itertools
from math import pi, tau
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import manifold3d as mf
import numpy as np
import trimesh

from robot.arm.bench_cad import Part
from robot.arm.bench_drive import box, groove_tool, pin

# Feetech ST3215-C047 pp. 6–7. Servo stands shaft end up, facing -Y.
CASE = (24.73, 35, 45.23)
FLOOR = 10
AXIS = FLOOR + CASE[2] - 12.5
HORN_FACE = -5  # illustrative assembled position
PCD = 14
SEAT = 4
RADIUS = 15
PITCH = 3.2
TURNS = 3
HEIGHT = 22


def path(turns):
    return pi / 4 + tau * turns, 16 - PITCH * turns


def drum():
    # Print on the horn face. Both rim transitions slope at 45 degrees.
    profile = np.array(
        [
            (0, 0),
            (18, 0),
            (18, 2),
            (15, 5),
            (15, 17.5),
            (18, 20.5),
            (18, HEIGHT),
            (0, HEIGHT),
        ]
    )
    body = mf.Manifold.revolve(mf.CrossSection([profile]), quality=192)
    body -= groove_tool(RADIUS, *path(np.linspace(0, TURNS, 541)[:, None]))
    body -= pin(0, 0, -1, 3.4, HEIGHT + 2)
    for angle in range(0, 360, 90):
        screw = pin(PCD / 2, 0, -1, 1.7, SEAT + 2) + pin(PCD / 2, 0, SEAT, 3.2, HEIGHT)
        body -= screw.rotate((0, 0, angle))
    # Exit on the free face between two screw wells. Leave the knot visible.
    _, z = path(0)
    port = pin(0, 0, 9, 1.4, 8).rotate((0, 90, 0)).translate((0, 0, z))
    port += pin(10, 0, z - 1.4, 1.4, HEIGHT)
    return body - port.rotate((0, 0, 45))


# The beam runs along Y. Pull along X through the top drum tangent.
BAR = 12.7
WALL = -106  # face toward the servo
SPACER = 3
LOAD_X = WALL + SPACER + BAR
LOAD_Z = AXIS + RADIUS
NEUTRAL = 2.125
LOAD_Y = HORN_FACE - path(NEUTRAL)[1]
SLOT_START = 12
SLOT_END = 80
OFFSET = 5
SPACING = 9.7
EXAMPLE_LENGTH = 80


def pillar(*, webs=True):
    # Align the cell continuously. Thin, removable print bridges divide the
    # long horizontal slot into short spans for printing the roof.
    body = box(WALL - 5, 46, FLOOR - 1, 10, 84, LOAD_Z + 12 - FLOOR)
    slot = box(WALL - 5, 46, LOAD_Z - 2.4, 12, SLOT_END - SLOT_START + 4.8, 4.8)
    if webs:
        for y in range(20, 80, 10):
            slot -= box(WALL - 5, y, LOAD_Z - 3, 14, 0.45, 6)
    for y in (10, 46, 82):
        foot = box(WALL + 10, y, FLOOR - 1, 22, 6, 2)
        top = box(WALL, y, LOAD_Z - 14, 2, 6, 2)
        body += (foot + top).hull()
    return body - slot


def mount():
    half = CASE[0] / 2 + 0.35
    depth = CASE[1] + 0.8
    base = box(-36, 43, 0, 168, 96, FLOOR) + pillar()
    for sign in (-1, 1):
        # Cheeks resist motor reaction. Keep clear of both end faces.
        base += box(sign * (half + 3), 17, FLOOR - 1, 6, 28, 40)
        # Turn the transverse tie tunnel up through the foot at each cheek.
        base -= box(sign * 22, 17, 3, 6, 7, FLOOR)
    base -= box(0, 17, 3, 45, 7, 3.5)
    for y in (-2, depth + 2):
        base += box(0, y, FLOOR - 1, 34, 4, 11)
    return base


def mesh(name, solid):
    part = Part(name)
    part.solid = solid
    return part.mesh()


def assembly(parts):
    scene = trimesh.Scene()

    def add(name, model, color):
        model.visual.face_colors = trimesh.visual.color.hex_to_rgba(color)
        scene.add_geometry(model, node_name=name)

    add("mount", parts["mount"].copy(), "#24857c")
    add("servo envelope", mesh("servo", box(0, 17.9, FLOOR, *CASE)), "#34435b")

    def place(model):
        model.apply_transform(
            trimesh.transformations.rotation_matrix(pi / 2, (1, 0, 0))
        )
        return model.apply_translation((0, HORN_FACE, AXIS))

    add("horn", place(mesh("horn", pin(0, 0, -2.5, 9.975, 2.5))), "#bac6d0")
    add("drum", place(parts["drum"].copy()), "#ef9939")
    # Example only. The free-end hardware depends on the user's bar.
    end = LOAD_Y - OFFSET + EXAMPLE_LENGTH
    bar = box(
        LOAD_X - BAR / 2,
        end - EXAMPLE_LENGTH / 2,
        LOAD_Z - BAR / 2,
        BAR,
        EXAMPLE_LENGTH,
        BAR,
    )
    for y in (end - OFFSET, end - OFFSET - SPACING):
        spacer = pin(0, 0, 0, 4, SPACER).rotate((0, 90, 0)).translate((WALL, y, LOAD_Z))
        add(f"spacer {y:g}", mesh("spacer", spacer), "#8995a1")
    add("example bar", mesh("bar", bar), "#bac6d0")
    # The free tangent leaves horizontally toward the cell.
    a, z = path(np.linspace(0, NEUTRAL, 240))
    points = np.column_stack([RADIUS * np.cos(a), RADIUS * np.sin(a), z])
    points = np.vstack([points, [LOAD_X, RADIUS, z[-1]]])
    cord = trimesh.util.concatenate(
        [
            trimesh.creation.cylinder(1, segment=[a, b], sections=12)
            for a, b in itertools.pairwise(points)
        ]
    )
    add("cord", place(cord), "#d95356")
    scene.apply_scale(0.001)
    return scene


def write(folder):
    folder.mkdir(parents=True, exist_ok=True)
    parts = {"mount": mesh("mount", mount()), "drum": mesh("drum", drum())}
    archive = folder / "winch.zip"
    assembly(parts).export(folder / "assembly.glb")
    with ZipFile(archive, "w", ZIP_DEFLATED) as pack:
        for name, model in parts.items():
            file = folder / f"{name}.stl"
            model.apply_translation(-model.bounds[0])
            model.export(file)
            check = trimesh.load_mesh(file)
            if not check.is_volume or check.body_count != 1:
                raise ValueError(f"Invalid STL {name}")
            pack.write(file, file.name)
        pack.write(folder / "assembly.glb", "assembly.glb")
        pack.write("hardware/winch.md", "winch.md")
    return archive


if __name__ == "__main__":
    print(write(Path("build/winch")))
