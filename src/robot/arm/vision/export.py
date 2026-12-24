"""Inspection meshes in metres. Keep the HOLD study separate from manufacturing exports."""

import numpy as np
import trimesh

from robot.arm.split.export import surface
from robot.arm.vision.model import Pose, guided, point
from robot.arm.vision.mounts import GLASS, METAL, X, bar
from robot.arm.vision.sweep import additions


def scene(study, loom, pose, detail=False):
    f = study.frames(pose)
    result = trimesh.Scene()

    def add(name, shape, color):
        result.add_geometry(surface(shape, color), node_name=name, geom_name=name)

    for link in ["forearm", "carrier", *study.hand] if detail else study.solids:
        for i, (key, m) in enumerate(study.placed(pose, f, [link])):
            if (
                detail
                and not key.startswith(("wrist", "ferrule"))
                and link == "forearm"
            ):
                continue
            add(f"{link} {key} {i}", m, "8192a3" if link in study.hand else "607184")
    for i, (key, m) in enumerate(study.routes(pose, f)):
        if detail and i < 6:
            continue
        add(key, m, "f5bc4d" if i < 9 else "b991f0")
    hand, boom, usb = additions(f, loom)
    for k, m in hand:
        side, part = k.split(" ", 1)
        cam = loom.cams[0 if side == "top" else 1]
        add(k, m, cam.parts[part][1])
    depth = loom.cams[2]
    for k, m in boom:
        add("A010 " + k, m, depth.parts[k][1])
    colors = {"upper": "d75a74", "lower": "58cfb9", "depth": "589aff"}
    # Keep the mounted inspection free of speculative USB routes and sightlines.
    for k, m in [] if detail else usb:
        add(k, m, METAL if "tie" in k else colors[k.split()[0]])
    return result


def add_axes(result, study, loom, pose):
    f = study.frames(pose)
    for i, cam in enumerate(loom.cams):
        start = point(f["hand" if i < 2 else "forearm"], cam.eye)
        end = point(f["hand"], study.pinch + (study.v.approach if i == 2 else 0) * X)
        axis = surface(bar(start, end, study.v.pad), GLASS if i < 2 else "ef893c")
        result.add_geometry(axis, node_name=f"optical axis {i}")


def save(result, path):
    result.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, X))
    result.export(path)


def write(study, loom, folder):
    s = study.arm.split
    for name, pose in [
        ("assembly", Pose(opening=0.5)),
        ("detail", Pose(opening=0.5)),
        ("folded", guided(study.arm, s.lift, s.command[1])),
    ]:
        model = scene(study, loom, pose, name == "detail")
        if name == "detail":
            axes = model.copy()
            add_axes(axes, study, loom, pose)
            save(axes, folder / "optics.glb")
        save(model, folder / f"{name}.glb")
