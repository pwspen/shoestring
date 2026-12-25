"""Handheld rail for two UVC cameras, in mm. Every fastener is an M3x16 or M3x20.

Rail frame: X along the rail, Y where parallel cameras look, Z up, top face at
z=0. Head frame: the swivel axis is Z, the lens looks along +Y and its front
glass sits on the axis, so turning a head does not move its viewpoint.
"""

from dataclasses import dataclass
from functools import cache
from math import cos, radians, sin, sqrt
from pathlib import Path

import manifold3d as mf
import numpy as np
import trimesh

from robot.arm import catalog
from robot.arm.spec import SpecError

M = mf.Manifold
SCREWS = (16, 20)  # either length fits every joint

# Rail
NEAR, FAR = 20.0, 75.0  # swivel axis from the middle, so 40 to 150 mm apart
WIDTH = 24.0
THICK = 8.0
RECESS = 2.0  # sinks the washer and part of the head below the rail
MARK = 0.6  # engraving depth
# Head
DISC = WIDTH  # its edge reads against the rail marks at any angle
BASE = 7.0
FLOOR = 2.8  # under the swivel nut
LENS = 27.0  # above the rail, so the disc stays 59° below the line of sight
FIT = 0.25  # around the board
RELIEF = 1.5  # behind the board for solder and parts
WEB = 4.0
SEAT = 1.2  # board edge that may be touched, front and back
NIP = 0.4  # gap left under the clamp ears so they pull onto the board
EAR = 9.0
TIE = 14.0  # tray above the board for the cable tie
# Clamp across the bare middle of the board, between the barrel and the plug
SPAN = (15.0, 26.0)
TUNNEL = 3.4  # clears the tallest part on the board
BAR = 3.0
# Grip
GRIP = (26.0, 28.0, 105.0)
CHAMFER = 7.0
GRIP_BOLT = 7.0  # from the middle, across the rail
GRIP_FLOOR = 5.0
TRIPOD = (6.7, 11.3, 5.8)  # 1/4-20 clearance, nut across flats, slot
BED = 180.0


@dataclass(frozen=True)
class Stock:
    pcb: tuple[float, ...]
    inset: tuple[float, ...]
    barrel: tuple[float, ...]
    plug: tuple[float, ...]
    ear_pitch: float
    bore: float
    head: tuple[float, ...]
    flats: float
    nut: float
    washer: tuple[float, ...]


@cache
def stock() -> Stock:
    parts = catalog.load()
    c, m3 = parts.cameras, parts.bolts["m3"]

    def mm(values):
        return tuple(1000 * v for v in values)

    s = Stock(
        mm(c.pcb),
        mm(c.lens_inset),
        mm(c.barrel),
        mm(c.connector),
        c.depth_ear[0] * 1000,
        m3.clearance * 1000,
        mm(m3.head),
        m3.nut[0] * 1000,
        m3.nut[1] * 1000,
        mm(m3.washer),
    )
    tip = max(SCREWS) - s.washer[1] - (THICK - RECESS)
    free = SPAN[0] - s.inset[1] - s.barrel[0] / 2, s.pcb[1] - s.plug[1] - SPAN[1]
    if tip >= LENS - s.barrel[0] / 2 or min(free) <= 0 or TUNNEL <= s.plug[2]:
        raise SpecError("camera rig: screw, barrel or plug meets the head")
    return s


def box(x, y, z):
    return M.cube([b - a for a, b in (x, y, z)]).translate([x[0], y[0], z[0]])


def rod(diameter, z, x=0.0, y=0.0, sides=64):
    return M.cylinder(z[1] - z[0], diameter / 2, quality=sides).translate([x, y, z[0]])


def hexagon(flats, z, x=0.0, y=0.0, turn=0.0):
    """Two corners on X at turn 0."""
    nut = M.cylinder(z[1] - z[0], flats / sqrt(3), quality=6)
    return nut.rotate([0, 0, turn]).translate([x, y, z[0]])


def along_y(shape, x, y, z):
    """Stand a Z-axis tool on Y, starting at y and running towards +Y."""
    return shape.rotate([-90, 0, 0]).translate([x, y, z])


def slot(width, z, side):
    ends = [rod(width, z, side * x) for x in (NEAR, FAR)]
    return M.batch_hull(ends)


@cache
def rail() -> M:
    s = stock()
    half = FAR + DISC / 2
    body = box((-half, half), (-WIDTH / 2, WIDTH / 2), (-THICK, 0))
    for side in (-1, 1):
        body -= slot(s.bore, (-THICK - 1, 1), side)
        body -= slot(s.washer[0] + 0.6, (-THICK - 1, RECESS - THICK), side)
        # The disc's outer edge meets a mark for every 5 mm of axis position.
        for at in np.arange(NEAR, FAR, 5):
            reach = 10.5 if at % 50 == 0 else 8 if at % 10 == 0 else 5
            x = side * (at + DISC / 2)
            for y in ((2.6, reach), (-reach, -2.6)):
                body -= box((x - 0.4, x + 0.4), y, (-MARK, 1))
        body -= rod(s.bore, (-THICK - 1, 1), y=side * GRIP_BOLT)
        # Later depth camera. Its nuts go in before the grip covers them.
        x = side * s.ear_pitch / 2
        body -= rod(s.bore, (-THICK - 1, 1), x)
        body -= hexagon(s.flats + 0.3, (-THICK - 1, s.nut + 0.3 - THICK), x, turn=30)
    return body


@cache
def edges():
    """Board edges in the head frame: x, z and the back and front faces in y."""
    s = stock()
    right = s.inset[0]
    low = LENS - s.inset[1]
    front = -s.barrel[1]
    return (
        (right - s.pcb[0], right),
        (low, low + s.pcb[1]),
        (front - s.pcb[2], front),
    )


def ears():
    x, z, _ = edges()
    middle = z[0] + sum(SPAN) / 2
    return [(x[0] - FIT - EAR / 2, middle), (x[1] + FIT + EAR / 2, middle)]


@cache
def head() -> M:
    s = stock()
    x, z, (back, front) = edges()
    rear = back - RELIEF - WEB
    wide = x[0] - FIT - EAR, x[1] + FIT + EAR
    body = rod(DISC, (0, BASE), sides=128)
    body += box((-7, 7), (rear, 0), (0, BASE))
    body += box(wide, (rear, front - NIP), (0, z[1] + TIE))
    # Pocket the board, then relieve behind it but leave a seat on both edges.
    body -= box((x[0] - FIT, x[1] + FIT), (back, 1), (z[0] - FIT, z[1] + TIE + 1))
    body -= box(
        (x[0] + SEAT, x[1] - SEAT), (back - RELIEF, 1), (z[0] + SEAT, z[1] + TIE + 1)
    )
    # Trim the thick sides above the clamp to a plain plate for the cable.
    body -= box((wide[0] - 1, wide[1] + 1), (back, 1), (z[0] + SPAN[1] + 3, 200))
    body -= rod(s.bore, (-1, BASE + 1))
    body -= hexagon(s.flats + 0.3, (FLOOR, BASE + 1))
    for at, high in ears():
        body -= along_y(rod(s.bore, (0, 40)), at, rear - 1, high)
        # Corners up and down, so the pocket roof prints without support.
        nut = hexagon(s.flats + 0.3, (0, s.nut + 1.2), turn=30)
        body -= along_y(nut, at, rear - 1, high)
    middle = sum(x) / 2
    for side in (-1, 1):
        at = middle + side * 4
        body -= box((at - 1, at + 1), (rear - 1, 1), (z[1] + 5, z[1] + 9))
    for angle in range(0, 91, 15):
        deep = 1.0 if angle % 45 == 0 else 0.6
        for side in (-1, 1):
            tick = box((DISC / 2 - deep, DISC), (-0.4, 0.4), (-1, BASE + 1))
            turn = angle if side > 0 else 180 - angle
            body -= tick.rotate([0, 0, turn])
    return body


@cache
def clamp() -> M:
    s = stock()
    x, z, (_, front) = edges()
    high = z[0] + SPAN[0], z[0] + SPAN[1]
    top = front + TUNNEL + BAR
    body = box((x[0] - FIT - EAR, x[1] + FIT + EAR), (front, top), high)
    body -= box(
        (x[0] + SEAT, x[1] - SEAT),
        (front - 1, front + TUNNEL),
        (high[0] - 1, high[1] + 1),
    )
    for at, up in ears():
        body -= along_y(rod(s.bore, (0, 40)), at, front - 1, up)
    return body


@cache
def grip() -> M:
    s = stock()
    x, y, tall = GRIP[0] / 2, GRIP[1] / 2, GRIP[2]
    a, b = x - CHAMFER, y - CHAMFER
    outline = [(x, b), (a, y), (-a, y), (-x, b), (-x, -b), (-a, -y), (a, -y), (x, -b)]
    top = -THICK
    body = mf.CrossSection([outline]).extrude(tall).translate([0, 0, top - tall])
    under = top - GRIP_FLOOR
    for side in (-1, 1):
        at = side * GRIP_BOLT
        body -= rod(s.bore, (top - 16, top + 1), y=at)
        # Nuts slide in from +X, flats on the slot walls.
        r = (s.flats + 0.3) / sqrt(3)
        body -= box(
            (-r, x + 1),
            (at - s.flats / 2 - 0.15, at + s.flats / 2 + 0.15),
            (under - 4.3, under),
        )
        body -= rod(4, (top - 6, top + 1), side * s.ear_pitch / 2)
    bore, flats, deep = TRIPOD
    base = top - tall
    body -= rod(bore, (base - 1, base + 18))
    body -= box(
        (-flats / sqrt(3), x + 1), (-flats / 2, flats / 2), (base + 6, base + 6 + deep)
    )
    return body


def camera() -> M:
    """Measured envelope, for fit checks and the assembly picture."""
    s = stock()
    x, z, (back, front) = edges()
    middle = sum(x) / 2
    plug = s.plug
    return (
        box(x, (back, front), z)
        + along_y(rod(s.barrel[0], (0, s.barrel[1])), 0, front, LENS)
        + box(
            (middle - plug[0] / 2, middle + plug[0] / 2),
            (front, front + plug[2]),
            (z[1] - plug[1], z[1]),
        )
    )


def swivel_screw(length=16) -> M:
    s = stock()
    under = RECESS - THICK - s.washer[1]
    return (
        rod(3, (under, under + length))
        + rod(s.head[0], (under - s.head[1], under))
        + rod(s.washer[0], (under, under + s.washer[1]))
    )


def clamp_screws(length=16) -> M:
    s = stock()
    top = edges()[2][1] + TUNNEL + BAR
    screws = [
        along_y(rod(3, (0, length)), x, top - length, z)
        + along_y(rod(s.head[0], (0, s.head[1])), x, top, z)
        for x, z in ears()
    ]
    return screws[0] + screws[1]


def place(shape: M, side: int, spacing: float, angle: float) -> M:
    """side -1 or 1. angle is between the two lines of sight, meeting in front."""
    return shape.rotate([0, 0, side * angle / 2]).translate([side * spacing / 2, 0, 0])


def target(spacing: float, angle: float) -> float:
    """Distance in front of the rail's middle where the lines of sight meet."""
    half = radians(angle / 2)
    return spacing / 2 * cos(half) / sin(half)


PARTS = {"rail": rail, "grip": grip, "head": head, "clamp": clamp}
COLORS = {
    "rail": (70, 84, 104, 255),
    "grip": (45, 54, 68, 255),
    "head": (232, 126, 52, 255),
    "clamp": (246, 178, 92, 255),
    "camera": (30, 140, 110, 255),
    "steel": (190, 196, 202, 255),
}


def mesh(shape: M, name: str = "") -> trimesh.Trimesh:
    data = shape.to_mesh()
    result = trimesh.Trimesh(data.vert_properties[:, :3], data.tri_verts)
    if name in PARTS and not (result.is_volume and result.body_count == 1):
        raise SpecError(f"camera rig: {name} is not one solid")
    return result


def flat(name: str) -> trimesh.Trimesh:
    """Print pose: rail marks down, grip on its side with the nut slots up, clamp bar down."""
    turn = {"rail": [180, 0, 0], "grip": [0, -90, 0], "head": [0] * 3}
    shape = PARTS[name]().rotate(turn.get(name, [-90, 0, 0]))
    result = mesh(shape, name)
    if name == "grip" and result.extents[2] != result.extents.min():
        raise SpecError("camera rig: grip must lie down")
    return result.apply_translation(-result.bounds[0])


def plate() -> trimesh.Trimesh:
    """One set on an A1 mini bed."""
    layout = [
        ("rail", 3, 6),
        ("grip", 8, 42),
        ("head", 8, 80),
        ("head", 56, 80),
        ("clamp", 104, 80),
        ("clamp", 104, 100),
    ]
    parts = [flat(name).apply_translation([x, y, 0]) for name, x, y in layout]
    result = trimesh.util.concatenate(parts)
    if result.bounds[0].min() < 0 or result.bounds[1].max() > BED:
        raise SpecError("camera rig: plate does not fit the bed")
    return result


def assembly(spacing=134.0, angle=90.0) -> trimesh.Scene:
    scene = trimesh.Scene()

    def add(shape, label, color):
        body = mesh(shape)
        body.visual = trimesh.visual.ColorVisuals(body, face_colors=COLORS[color])
        scene.add_geometry(body, geom_name=label)

    add(rail(), "rail", "rail")
    add(grip(), "grip", "grip")
    for side in (-1, 1):
        for name, shape, color in (
            ("head", head(), "head"),
            ("clamp", clamp(), "clamp"),
            ("camera", camera(), "camera"),
            ("screws", swivel_screw() + clamp_screws(), "steel"),
        ):
            add(place(shape, side, spacing, angle), f"{name}{side}", color)
    return scene


def write(folder: Path) -> Path:
    folder.mkdir(parents=True, exist_ok=True)
    for name in PARTS:
        flat(name).export(folder / f"{name}.stl")
    for angle in (0, 60, 90):
        assembly(angle=angle).apply_scale(0.001).export(folder / f"rig-{angle}.glb")
    path = folder / "camera-rig.stl"
    plate().export(path)
    return path


if __name__ == "__main__":
    print(write(Path("build/camera-rig")))
