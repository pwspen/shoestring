"""Standalone GIM8108 torque fixture. X along tube, Z out of motor, mm."""

import json
from math import cos, pi, sin, sqrt
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

from robot.arm import catalog, spec
from robot.arm.bench_cad import Part
from robot.arm.bench_view import assembly

MM = 1000
STOCK = catalog.load()
MOTOR = STOCK.motors["gim8108"]
BOLT = STOCK.bolts["m3"]
CLEAR = MM * BOLT.clearance
BORE = MM * spec.load().tube.outer + 0.1
GAP = 1.0
TIE = 18
EAR = 9.5
SIDE = 27
BACK = 30
PAD = 4
SEAT = 7.5
PLATE = 11


def circle(count, radius, phase=0):
    for i in range(count):
        angle = phase + 2 * pi * i / count
        yield radius * cos(angle), radius * sin(angle)


def clamp(name, length, sign, *, saddle=False, eye=False):
    """A constant section along X except for the fasteners and motor pad."""
    half = length / 2
    part = Part(name, 95 if length == TIE else 0)
    depth = BACK if saddle else EAR
    low = GAP / 2 if sign > 0 else -depth
    part.box("ears", (-half, -33, low), (length, 66, depth - GAP / 2))
    if saddle:
        part.round("landing", (0, 0, -BACK - PAD), 33.6, PAD + 1, cut=False)
    else:
        part.round("arch", (-half, 0, 0), 51, length, "X", cut=False)
        part.box(
            "split",
            (-half - 1, -27, -26 if sign > 0 else -GAP / 2),
            (length + 2, 54, 26 + GAP / 2),
            cut=True,
        )
        for side in (-1, 1):
            part.box(
                f"washer flat {side}",
                (-half - 1, 22.5 if side > 0 else -28, EAR if sign > 0 else -27),
                (length + 2, 5.5, 27 - EAR),
                cut=True,
            )
    if eye:
        part.round("lug", (-half, 0, 32), 20, length, "X", cut=False)
        part.round("cord", (-half - 1, 0, 32), 8, length + 2, "X")
        for i, (start, d, end) in enumerate([(-half - 1, 12, 8), (half - 1, 8, 12)]):
            part.round(f"cord bevel {i}", (start, 0, 32), d, 2, "X", tip=end)
    part.round("tube", (-half - 1, 0, 0), BORE, length + 2, "X")
    stations = [0] if length == TIE else [-35, 35]
    for x in stations:
        for y in (-SIDE, SIDE):
            part.round(f"clamp {x} {y}", (x, y, low - 1), CLEAR, depth + 2)
            if sign < 0:
                trap = 4 if saddle else 3
                radius = (MM * BOLT.nut[0] + 0.35) / sqrt(3)
                points = [(x + u, y + v) for u, v in circle(6, radius)]
                part.prism(f"nut {x} {y}", points, -depth - 1, trap + 1, cut=True)
    return part


def saddle():
    part = clamp("saddle", 100, -1, saddle=True)
    pattern = MOTOR.output_holes
    radius = MM * pattern.circle / 2
    face = -BACK - PAD
    for i, (x, y) in enumerate(circle(pattern.count, radius)):
        part.round(f"output {i}", (x, y, face - 1), CLEAR, SEAT + 2)
        part.round(f"driver {i}", (x, y, face + SEAT), 8.2, BACK + PAD)
    # Existing heads between alternate pairs of M3 holes, vendor front view.
    for i, (x, y) in enumerate(circle(3, radius, pi / 6)):
        part.round(f"head relief {i}", (x, y, face - 1), 8, 7)
    pitch, pin = MOTOR.output_pins
    for i, (x, y) in enumerate(circle(3, MM * pitch / 2, pi / 2)):
        part.round(f"pin relief {i}", (x, y, face - 1), MM * pin + 1.6, 7)
    part.round("centre relief", (0, 0, face - 1), 13, 7)
    return part


def stand():
    """Motor against z=0. Rear cover, cable and driver access through the plate."""
    part = Part("stand", -150)
    part.box("upright", (-60, -80, 0), (120, 137, PLATE))
    part.box("foot", (-80, -80, 0), (160, 12, 76))
    for side in (-1, 1):
        part.prism(f"brace {side}", [(-70, 9), (24, 9), (-70, 71)], side * 54 - 4, 8)
        for z in (21, 59):
            part.round(f"anchor {side} {z}", (side * 69, -81, z), CLEAR, 14, "Y")
    part.round("rear access", (0, 0, -1), 78, PLATE + 2)
    pattern = MOTOR.housing_holes
    for i, (x, y) in enumerate(
        circle(pattern.count, MM * pattern.circle / 2, pi / pattern.count)
    ):
        part.round(f"housing {i}", (x, y, -1), CLEAR, PLATE + 2)
    return part


def parts():
    return [
        saddle(),
        clamp("cap", 100, 1),
        clamp("tie-base", TIE, -1),
        clamp("tie-eye", TIE, 1, eye=True),
        stand(),
    ]


def write(folder: Path):
    folder.mkdir(parents=True, exist_ok=True)
    archive = folder / "gim8108.zip"
    commands = []
    with ZipFile(archive, "w", ZIP_DEFLATED) as out:
        models = parts()
        for part in models:
            path = folder / f"{part.name}.stl"
            part.mesh(print_pose=True).export(path)
            out.write(path, path.name)
            commands.extend(part.commands)
        script = folder / "fixture.json"
        script.write_text(json.dumps({"commands": commands}, indent=1) + "\n")
        out.write(script, script.name)
        view = folder / "assembly.glb"
        assembly(view, models, MOTOR, -BACK - PAD)
        out.write(view, view.name)
        out.write("hardware/bench.md", "assembly.md")
    return archive


if __name__ == "__main__":
    print(write(Path("build/bench")))
