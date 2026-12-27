"""SolidCraft assembly for the installed arm. Only topology studies supply meshes."""

import json
import shutil
import subprocess
from collections import defaultdict
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from robot.arm import cad, drive_cad, hand_cad, integrated
from robot.arm.features import Body, step
from robot.arm.solid import WORLD, Hinge
from robot.arm.trio import direct
from robot.arm.trio.assembly import CORD

OPTIMIZED = {"lift": "Shoulder lift", "support": "Elbow fork", "drum": "Rotor 01"}


def insert(folder, component, part, origin):
    name = OPTIMIZED[part.name]
    path = folder / f"{part.name}.glb"
    visual = part.visual
    obj = trimesh.Trimesh(visual.vertices + origin, visual.indices, process=False)
    integrated.painted(obj, visual.color)
    scene = trimesh.Scene()
    scene.add_geometry(obj, geom_name=name, node_name=name)
    scene.export(path)
    return [
        step("file.insert_mesh", name=name, path=str(path), up="z"),
        step("joint.rigid_group", occurrences=[component + ":1", name + ":1"]),
    ]


def script(arm, folder):
    bodies, hinges, base = integrated.cad_assembly(arm)
    bodies = {WORLD: base, **bodies}
    pinion = next(s for s in bodies["upper_arm"] if s.name == "pinion")
    bodies["upper_arm"].remove(pinion)
    bodies["pinion"] = [pinion]
    hinges = [
        *hinges,
        Hinge("pinion_turn", "upper_arm", "pinion", (0, 1, 0), (0, 0, 0)),
    ]
    origins = cad.component_origins(hinges, WORLD)
    fixed = [s for s in bodies["hand"] if not isinstance(s, integrated.Component)]
    steps = []
    imports = []
    for component, items in bodies.items():
        colors = defaultdict(list)
        origin = np.asarray(origins[component])

        def add(body, color, colors=colors):
            steps.extend(body.steps)
            colors[color].append(body.name)

        for part in items:
            name = f"{component}.{part.name}"
            if not isinstance(part, integrated.Component):
                steps.extend(cad._solid_steps(name, part, origin))
                colors[arm.materials[part.material].color].append(name)
                continue
            if part.name in OPTIMIZED:
                imports.extend(insert(folder, component, part, origin))
                continue
            color = (
                "#"
                + bytes(
                    np.round(np.asarray(part.visual.color) * 255).astype("uint8")
                ).hex()
            )
            if component in ("thumb", "pair", "hand"):
                for body in hand_cad.parts(arm, part.name, name, origin * 1000, fixed):
                    add(body, color)
            else:
                add(drive_cad.part(arm, part, name, origin * 1000), color)
        if component == "turret":
            # Static coil envelopes stop short of the pin hooks in the preview pose.
            p = arm.trio.direct
            stock = direct.STOCK.extensions[p.part]
            angle = np.radians(arm.trio.preview_pose[0])
            axis = np.array(
                [p.radius * np.cos(angle), 0, p.radius * np.sin(angle) - p.post]
            )
            length = np.linalg.norm(axis)
            axis = axis / length
            for side in (-1, 1):
                body = Body(f"turret.spring {side}", origin * 1000)
                start = np.array([0, side * p.lane, arm.trio.height + p.post])
                body.cylinder(
                    "coil envelope",
                    start + p.hook * axis,
                    stock.outer * 500,
                    length - 2 * p.hook,
                    axis,
                )
                add(body, "#1ab3d9")
        if component == "upper_arm":
            for body in drive_cad.tendon(arm, origin * 1000):
                add(body, CORD)
        steps.append(step("component.create", name=component, activate=False))
        for color, names in colors.items():
            steps.append(step("appearance.assign", bodies=names, color=color))
        steps.append(
            step(
                "component.move_bodies",
                component=component,
                bodies=[n for group in colors.values() for n in group],
            )
        )
    steps.extend(imports)
    steps.extend(cad.joint_steps(hinges, origins))
    steps.append(step("joint.motion_link", a="elbow_flex", b="pinion_turn", ratio=2))
    lift, fold = arm.trio.preview_pose
    for joint, value in [
        ("shoulder_lift", lift),
        ("elbow_flex", fold),
        ("thumb", np.degrees(arm.ribbed.pinch)),
        ("pair", np.degrees(arm.ribbed.pinch)),
    ]:
        steps.append(step("joint.drive", joint=joint, value=value))
    steps.append(step("browser.visibility", folder="sketches", visible=False))
    steps.append(step("view.fit"))
    return {"commands": steps}


def write(arm, path: Path, *, build=True):
    path.parent.mkdir(parents=True, exist_ok=True)
    data = script(arm, path.resolve().parent)

    def serialize():
        return (
            json.dumps(data, default=lambda value: value.tolist(), allow_nan=False)
            + "\n"
        )

    path.write_text(serialize())
    print(
        f"{path} · editable fit assembly with three optimized meshes. HOLD fabrication."
    )
    if build and shutil.which(cad.CLI):
        # Keep the portable batch free of a save command targeting the host.
        design = path.resolve().with_suffix(".sc")
        data["commands"].append(step("file.save_as", path=str(design), overwrite=True))
        with TemporaryDirectory() as tmp:
            local = Path(tmp) / path.name
            local.write_text(serialize())
            subprocess.run([cad.CLI, "run", str(local)], check=True)
        print(design)
