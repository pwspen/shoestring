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
# Show the case seated flush. Keep relief independent of this envelope.
BACK = 34.8
CASE = (24.73, BACK, 45.23)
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
FRONT = -4
DEPTH = BACK - FRONT
MID = (BACK + FRONT) / 2
TOWER = 12
SLOT_LOW = AXIS + 10
SLOT_HIGH = AXIS + 25
SLOT_RADIUS = 2.3
OFFSET = 5
SPACING = 9.7
CELL_LENGTH = 75.2
# Centre the last pair on the fixed holes of the measured beam.
LAST_SLOT = LOAD_Y + CELL_LENGTH - 2 * OFFSET
SLOTS = tuple(LAST_SLOT - i * SPACING for i in reversed(range(4)))
TOWER_BACK = LAST_SLOT + 4  # Support the entire Ø8 washer.
CEILING = 55.8
KEEPER_X = -18.5
KEEPER_Z = 22
WASHER = 1.5
SEAT_Y = 31.5  # 0.5 mm below the 32 mm case section
NUT_Y = 24.5
HALF = CASE[0] / 2 + 0.35
PULL_WALL = 10
OTHER_WALL = 7
LEFT = WALL - TOWER
RIGHT = HALF + OTHER_WALL
RIB = 6
ROOT = 3


def pillar():
    # Continuous top and bottom rails connect the posts between vertical slots.
    body = box(
        WALL - TOWER / 2,
        (FRONT + TOWER_BACK) / 2,
        FLOOR - 1,
        TOWER,
        TOWER_BACK - FRONT,
        79 - (FLOOR - 1),
    )
    for y in SLOTS:
        ends = [
            pin(0, 0, 0, SLOT_RADIUS, TOWER + 2)
            .rotate((0, 90, 0))
            .translate((WALL - TOWER - 1, y, z))
            for z in (SLOT_LOW, SLOT_HIGH)
        ]
        body -= (ends[0] + ends[1]).hull()
    for edge, inward in ((FRONT, 1), (TOWER_BACK, -1)):
        body += brace(edge, inward)
    return body


def brace(edge, inward):
    """Flush outer face, with quarter-round roots on the inside face."""
    y = edge + inward * RIB / 2
    high = LOAD_Z - 12
    # Build the root rounds on full lands, then trim through them in one plane.
    foot = box(WALL + 10, y, FLOOR - 1, 22, RIB, 4.5)
    top = box(WALL + 1.25, y, high - 2, 4.5, RIB, 2)
    rib = (foot + top).hull()
    center = edge + inward * (RIB + ROOT)
    strip = center - inward * ROOT / 2
    toe = box(WALL + 10, strip, FLOOR - 1, 22, ROOT, ROOT + 1)
    roll = pin(0, 0, 0, ROOT, 24).rotate((0, 90, 0))
    rib += toe - roll.translate((WALL - 2, center, FLOOR + ROOT))
    heel = box(
        WALL + (ROOT - 1) / 2, strip, FLOOR - 1, ROOT + 1, ROOT, high - FLOOR + 1
    )
    rib += heel - pin(WALL + ROOT, center, FLOOR - 2, ROOT, high - FLOOR + 3)
    # The exposed slope meets the wall at high and the foot 21 mm away.
    normal = np.array([FLOOR - high, 0.0, -21.0])
    normal /= np.linalg.norm(normal)
    return rib.trim_by_plane(normal, normal @ [WALL, 0, high])


def cheek(side, thickness, radius):
    """Full-height servo wall with a concave root and rounded top corners."""
    outer = side * (HALF + thickness)
    wall = box(side * (HALF + thickness / 2), MID, FLOOR - 1, thickness, DEPTH, 56)
    if not radius:
        return wall
    # Fill the material outside a tangent cylinder at the wall/foot joint.
    root = box(outer + side * radius / 2, MID, FLOOR - 1, radius, DEPTH, radius + 1)
    arc = pin(0, 0, 0, radius, DEPTH + 2, quality=256).rotate((-90, 0, 0))
    wall += root - arc.translate((outer + side * radius, FRONT - 1, FLOOR + radius))
    return wall


def keeper_pin(y, radius, length, quality=96):
    return (
        pin(0, 0, y, radius, length, quality=quality)
        .rotate((-90, 0, 0))
        .translate((KEEPER_X, 0, KEEPER_Z))
    )


def keeper(contact=BACK):
    """Screw, broad retaining washer and slide-in M4 hex nut."""
    head = contact + WASHER
    screw = keeper_pin(head - 12, 2, 12) + keeper_pin(head, 3.5, 4)
    washer = keeper_pin(contact, 9, WASHER) - keeper_pin(contact - 1, 2.2, WASHER + 2)
    nut = keeper_pin(NUT_Y, 7 / np.sqrt(3), 3.2, quality=6) - keeper_pin(
        NUT_Y - 1, 2.1, 5
    )
    return {"M4x12": screw, "retaining washer": washer, "captured nut": nut}


def foot():
    """Extend only the tower end, rounding both corners of the rear step."""
    step = -65
    radius = 10
    plate = box((LEFT + RIGHT) / 2, MID, 0, RIGHT - LEFT, DEPTH, FLOOR)
    extension = box(
        (LEFT + step) / 2,
        (BACK + TOWER_BACK) / 2,
        0,
        step - LEFT,
        TOWER_BACK - BACK,
        FLOOR,
    )
    for side, y in ((-1, TOWER_BACK - radius), (1, BACK + radius)):
        corner = box(
            step + side * radius / 2, y - side * radius / 2, 0, radius, radius, FLOOR
        )
        outside = corner - pin(
            step + side * radius, y, -1, radius, FLOOR + 2, quality=256
        )
        if side < 0:
            extension -= outside
        else:
            plate += outside
    return plate + extension


def mount():
    base = foot() + pillar()
    base += cheek(-1, PULL_WALL, 14) + cheek(1, OTHER_WALL, 0)
    base += box(0, MID, CEILING, 26, DEPTH, 65 - CEILING)
    for y, direction in ((FRONT + 4, -1), (BACK - 4, 1)):
        corner = box(0, y + direction * 2, 61, 55, 4, 5)
        round_tool = pin(0, 0, 0, 4, 60).rotate((0, 90, 0)).translate((-30, y, 61))
        base -= corner - round_tool
    # Close the sleeve at the front, leaving the spline and horn accessible.
    base += box(0, FRONT / 2, FLOOR - 1, 26, -FRONT, 50)
    base -= (
        pin(0, 0, FRONT - 1, 12.5, 6, quality=256)
        .rotate((-90, 0, 0))
        .translate((0, 0, AXIS))
    )
    # The washer reaches the case before it bottoms against the sleeve.
    base -= keeper_pin(SEAT_Y, 10, BACK - SEAT_Y + 1)
    base -= keeper_pin(19, 2.25, 17)
    # Nut slides in from the left, flats horizontal.
    base -= box(KEEPER_X + 4.2 - 8, NUT_Y + 1.4, KEEPER_Z - 3.65, 16, 3.6, 7.3)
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
    add("servo envelope", mesh("servo", box(0, CASE[1] / 2, FLOOR, *CASE)), "#34435b")

    for name, solid in keeper().items():
        add(name, mesh(name, solid), "#abb8c2")

    def place(model):
        model.apply_transform(
            trimesh.transformations.rotation_matrix(pi / 2, (1, 0, 0))
        )
        return model.apply_translation((0, HORN_FACE, AXIS))

    add("horn", place(mesh("horn", pin(0, 0, -2.5, 9.975, 2.5))), "#bac6d0")
    add("drum", place(parts["drum"].copy()), "#ef9939")
    # The beam envelope omits the free-end fitting.
    end = LOAD_Y - OFFSET + CELL_LENGTH
    bar = box(
        LOAD_X - BAR / 2,
        end - CELL_LENGTH / 2,
        LOAD_Z - BAR / 2,
        BAR,
        CELL_LENGTH,
        BAR,
    )
    for y in (end - OFFSET, end - OFFSET - SPACING):
        spacer = pin(0, 0, 0, 4, SPACER).rotate((0, 90, 0)).translate((WALL, y, LOAD_Z))
        add(f"spacer {y:g}", mesh("spacer", spacer), "#8995a1")
    add("75.2 mm bar", mesh("bar", bar), "#bac6d0")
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
