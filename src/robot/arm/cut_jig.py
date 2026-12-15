"""Open tube length gauges. SolidCraft and the printable meshes share the same cuts.

All jig geometry is in mm, with the bed at z=0 and the cutter cheek at x=0.
The cutter stays outside the gauge. Remove the gauge after scoring the tube.
"""

import json
from pathlib import Path

import manifold3d as mf
import trimesh

from robot.arm import catalog
from robot.arm.spec import Arm, SpecError

WALL = 9.0  # along screw
FLOOR = 4.0
WIDTH = 18.0
PAD = 6.0  # axial thickness
INSERT = 4.0  # screw into the back of the foot
OFFSET = (3.0, 15.0)  # assumed wheel-to-cheek range, verify before printing
SCREW = 30.0
MM = 1000


def script(arm: Arm) -> list[dict]:
    """Two separately calibrated channels and two round feet, laid out for printing."""
    bolt = catalog.load().bolts["m3"]
    dia, bore = (v * MM for v in arm.drive.rod)
    track = dia + 0.5
    axis = FLOOR + dia / 2
    height = FLOOR + dia
    flats, thick = (v * MM for v in bolt.nut)
    pad_dia = dia - 0.6
    if not bore < pad_dia < track < WIDTH or arm.arm.cut_allowance <= 0:
        raise SpecError("cutting jig must support the rim and leave finishing stock")
    overhang = WALL + PAD + 1 - OFFSET[0]
    if (
        SCREW / MM not in bolt.lengths
        or SCREW - (overhang + OFFSET[1] - PAD + INSERT) < thick
    ):
        raise SpecError(
            "cutting jig screw cannot reach the foot with the locknut fitted"
        )

    steps = []

    def step(shape: str, name: str, *, cut: str = "", **dimensions) -> None:
        operation = (
            {"operation": "cut", "targets": [cut]}
            if cut
            else {"operation": "new", "body_name": name}
        )
        steps.append(
            {
                "command": "solid." + shape,
                "params": {"name": name, **dimensions, **operation},
            }
        )

    for i, (label, length) in enumerate(
        (("Clamp", arm.arm.clamp_sleeve), ("Core", arm.arm.core_sleeve))
    ):
        y = i * (WIDTH + 5)
        end = (length + arm.arm.cut_allowance) * MM + overhang
        if end <= WALL + PAD + OFFSET[1]:
            raise SpecError("cutting jig too short for the cutter")
        step(
            "box",
            label,
            corner=[0, y - WIDTH / 2, 0],
            length=end,
            width=WIDTH,
            height=height,
        )
        step(
            "box",
            label + " channel",
            cut=label,
            corner=[-1, y - track / 2, FLOOR],
            length=end - WALL + 1,
            width=track,
            height=height,
        )
        # Slot opens upward. Nut corners point up and down, flats against the walls.
        slot = thick + 0.4
        step(
            "box",
            label + " nut pocket",
            cut=label,
            corner=[
                end - (WALL + slot) / 2,
                y - (flats + 0.3) / 2,
                axis - flats / 3**0.5 - 0.2,
            ],
            length=slot,
            width=flats + 0.3,
            height=height,
        )
        step(
            "cylinder",
            label + " adjuster",
            cut=label,
            base=[end - WALL - 1, y, axis],
            axis="X",
            diameter=bolt.clearance * MM,
            height=WALL + 2,
        )
        # Print the contact face flat. A bare M3 tip would go inside the stock.
        foot = label + " foot"
        step(
            "cylinder",
            foot,
            base=[end + 10, y, 0],
            axis="Z",
            diameter=pad_dia,
            height=PAD,
        )
        step(
            "cylinder",
            foot + " pilot",
            cut=foot,
            base=[end + 10, y, PAD - INSERT - 0.5],
            axis="Z",
            diameter=bolt.tap_drill * MM,
            height=INSERT + 1,
        )
    return steps


def mesh(steps: list[dict]) -> trimesh.Trimesh:
    """Evaluate the jig's box and cylinder operations without the desktop CAD app."""
    bodies: dict[str, mf.Manifold] = {}
    for step in steps:
        p = step["params"]
        if step["command"] == "solid.box":
            tool = mf.Manifold.cube((p["length"], p["width"], p["height"])).translate(
                p["corner"]
            )
        else:
            tool = mf.Manifold.cylinder(p["height"], p["diameter"] / 2, quality=96)
            if p["axis"] == "X":
                tool = tool.rotate((0, 90, 0))
            tool = tool.translate(p["base"])
        if p["operation"] == "new":
            bodies[p["body_name"]] = tool
        else:
            bodies[p["targets"][0]] -= tool
    result = mf.Manifold.batch_boolean(list(bodies.values()), mf.OpType.Add).to_mesh()
    return trimesh.Trimesh(result.vert_properties[:, :3], result.tri_verts)


def write(arm: Arm, folder: Path) -> Path:
    steps = script(arm)
    path = folder / "prints" / "cut_jig.stl"
    path.parent.mkdir(parents=True, exist_ok=True)
    mesh(steps).export(path)
    (folder / "cut_jig.json").write_text(
        json.dumps({"commands": steps}, indent=1) + "\n"
    )
    return path
