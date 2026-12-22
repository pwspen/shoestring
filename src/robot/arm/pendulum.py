"""Unpowered double pendulum fit fixture. X along each tube, Z along the pin, mm."""

import io
import json
from functools import lru_cache
from math import pi, sqrt
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import trimesh

from robot.arm import bench
from robot.arm.bench_cad import Part
from robot.arm.spec import SpecError

BEARING = bench.STOCK.bearings["625"]
PIN = bench.STOCK.shoulder_bolts["s5"]
NUT = bench.STOCK.bolts[PIN.thread]
SHOULDER = 12
TUBE = 457.2
WIDTH = 22
OUTER = 44.5
LUG = 22
SPLIT = 2
EAR = 7.5
SCREW_Y = -26.5
LAND = 24  # under shoulder head
SPACER = (SHOULDER - 2000 * BEARING.width) / 2
SEAT = LAND + SPACER
FACE = SEAT + 2000 * BEARING.width + 0.15
WASHER = 1000 * NUT.washer[1]
WEB = 3.2
ANCHOR = 28.2
OFFSET = LAND + SHOULDER + WASHER + ANCHOR
POCKET = ANCHOR - WEB
COVER = 2  # extend each tube past the outer edge of the clamp
MOTOR_INSET = 50 + COVER
END = WIDTH / 2 + COVER
REACH = TUBE - MOTOR_INSET - END
UPPER = TUBE - END
BEARING_BORE = 1000 * BEARING.outer + 0.05
DRIVER = 10.5


def collar(name, anchor=False, bore=bench.BORE):
    """Build in part coordinates, with the hinge face toward +Z."""
    p = Part(name, 65 if anchor else 0)
    left = -WIDTH / 2
    p.round("band", (left, 0, 0), OUTER, WIDTH, "X", cut=False)
    p.box("pinch ears", (left, -31.5, -EAR), (WIDTH, 14, 2 * EAR))
    face = ANCHOR if anchor else FACE
    p.round("pivot boss", (0, 0, 17), LUG, face - 17, cut=False)
    p.box("sensor pad", (-9, 19, -4), (18, 8, 8))
    p.round("tube", (left - 1, 0, 0), bore, WIDTH + 2, "X")
    p.box("flex gap", (left - 1, -33, -SPLIT / 2), (WIDTH + 2, 18, SPLIT), cut=True)
    p.round("pinch screw", (0, SCREW_Y, -EAR - 1), bench.CLEAR, 2 * EAR + 2)
    for x in (-6, 6):
        p.round(f"sensor pilot {x}", (x, 21, 0), 1.6, 7, "Y")
    if anchor:
        p.round("thread clearance", (0, 0, POCKET - 1), 1000 * NUT.clearance, WEB + 2)
        p.prism(
            "M4 hex",
            (list(bench.circle(6, (1000 * NUT.nut[0] + 0.3) / sqrt(3)))),
            0,
            POCKET,
            cut=True,
        )
        p.commands.append(
            {
                "command": "sketch.constraint.fix",
                "params": {
                    "sketch": f"{name} M4 hex outline",
                    "entities": [f"l{i}" for i in range(1, 7)],
                    "fixed": True,
                },
            }
        )
    else:
        p.round("head access", (0, 0, -25), DRIVER, SEAT + 26)
        p.round("shield relief", (0, 0, SEAT - 2), 13.5, 3)
        p.round("bearing pair", (0, 0, SEAT), BEARING_BORE, FACE - SEAT + 1)
    return p


def coupon():
    p = Part("bearing-gauge", 110)
    p.round("rim", (0, 0, 0), LUG, 6, cut=False)
    p.round("seat", (0, 0, -1), BEARING_BORE, 8)
    p.box("foot", (-11, -10, 0), (2.5, 20, 6))
    return p


def check():
    radius = (bench.BORE - 0.1) / 2
    if not (
        1000 * PIN.shoulder == 1000 * BEARING.bore
        and SHOULDER / 1000 in PIN.lengths
        and LAND - 1000 * PIN.head[1] > radius + 1
        and 1000 * NUT.nut[1] + 1000 * NUT.pitch
        <= 1000 * PIN.thread_length - WASHER - WEB
        and OFFSET - LAND - SHOULDER - 1000 * PIN.thread_length > radius + 1
        and FACE < OFFSET - ANCHOR
        and OFFSET > 2 * bench.BACK
        and SPACER > 0
    ):
        raise SpecError("Check shoulder, nut engagement and folded clearance")


def assembly(lower, upper, base):
    scene = trimesh.Scene()

    def add(label, mesh, color, pos=(0, 0, 0), flip=False):
        if flip:
            mesh.apply_transform(trimesh.transformations.rotation_matrix(pi, (0, 1, 0)))
        mesh.apply_translation(pos)
        mesh.visual.face_colors = trimesh.visual.color.hex_to_rgba(color)
        scene.add_geometry(mesh, node_name=label, geom_name=label)

    teal, orange, steel, black = "#078477", "#ed8735", "#a0b4c8", "#34435b"
    add("Lower bearing clamp", lower.mesh(), teal)
    add("Upper anchor clamp", upper.mesh(), orange, (0, 0, OFFSET), True)
    radius = (bench.BORE - 0.1) / 2
    for name, sign, z in (("Lower", -1, 0), ("Upper", 1, OFFSET)):
        # OD envelopes only. Wall gauge unknown.
        tube = trimesh.creation.cylinder(radius, TUBE, sections=96)
        tube.apply_transform(trimesh.transformations.rotation_matrix(pi / 2, (0, 1, 0)))
        add(name + " tube", tube, steel, (sign * (TUBE / 2 - END), 0, z))
    for p in base:
        add(p.name, p.mesh(), teal, (-REACH, 0, 0))
    for i in range(2):
        w = BEARING.width * 1000
        add(
            f"625 {i + 1}",
            trimesh.creation.annulus(BEARING.bore * 500, BEARING.outer * 500, height=w),
            black,
            (0, 0, SEAT + (i + 0.5) * w),
        )
    for label, dia, h, z in [
        ("Head", 1000 * PIN.head[0], 1000 * PIN.head[1], LAND - 1000 * PIN.head[1]),
        ("Shoulder", 1000 * PIN.shoulder, SHOULDER, LAND),
        ("Thread", 1000 * NUT.diameter, 1000 * PIN.thread_length, LAND + SHOULDER),
    ]:
        add(label, trimesh.creation.cylinder(dia / 2, h), steel, (0, 0, z + h / 2))
    for label, z in [
        ("Head spacer", LAND),
        ("Anchor spacer", LAND + SHOULDER - SPACER),
    ]:
        add(
            label,
            trimesh.creation.annulus(BEARING.bore * 500, 4, height=SPACER),
            steel,
            (0, 0, z + SPACER / 2),
        )
    add(
        "M4 washer",
        trimesh.creation.annulus(2.15, 500 * NUT.washer[0], height=WASHER),
        steel,
        (0, 0, LAND + SHOULDER + WASHER / 2),
    )
    add(
        "M4 nut",
        trimesh.creation.cylinder(
            1000 * NUT.nut[0] / sqrt(3), 1000 * NUT.nut[1], sections=6
        ),
        black,
        (0, 0, OFFSET - POCKET + 500 * NUT.nut[1]),
    )
    for i, plane in enumerate([0, OFFSET]):
        add(
            f"Clamp bolt {i}",
            trimesh.creation.cylinder(1.5, 20),
            steel,
            (0, SCREW_Y, plane - 2),
        )
        add(
            f"Clamp head {i}",
            trimesh.creation.cylinder(2.75, 3),
            black,
            (0, SCREW_Y, plane + 9.5),
        )
        add(
            f"Clamp nut {i}",
            trimesh.creation.cylinder(5.5 / sqrt(3), 2.4, sections=6),
            black,
            (0, SCREW_Y, plane - 9.2),
        )
    scene.apply_transform(trimesh.transformations.rotation_matrix(pi / 2, (0, 0, 1)))
    scene.apply_scale(0.001)
    return scene.export(file_type="glb")


@lru_cache(maxsize=1)
def kit():
    check()
    lower, upper = collar("lower-625"), collar("upper-M4", True)
    base = [bench.saddle(), bench.clamp("cap", 100, 1)]
    parts = [lower, upper, coupon()]
    output = io.BytesIO()
    with ZipFile(output, "w", ZIP_DEFLATED) as out:
        for p in parts + base + [bench.stand()]:
            prefix = "" if p in parts else "existing-bench/"
            out.writestr(
                prefix + p.name + ".stl",
                p.mesh(print_pose=True).export(file_type="stl"),
            )
        out.writestr("assembly.glb", assembly(lower, upper, base))
        out.writestr(
            "hinge.json",
            json.dumps(
                {"commands": [step for p in parts for step in p.commands]}, indent=1
            ),
        )
        out.write("hardware/pendulum.md", "assembly.md")
        out.write("hardware/bench.md", "existing-bench/bench.md")
    return output.getvalue()


if __name__ == "__main__":
    path = Path("build/pendulum/pendulum.zip")
    path.parent.mkdir(exist_ok=True, parents=True)
    path.write_bytes(kit())
    with ZipFile(path) as pack:
        pack.extractall(path.parent)
    print(path)
