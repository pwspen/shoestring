"""Shop views before fitting the electronics. The actual two prints share Z=0."""

from dataclasses import replace

import numpy as np
import trimesh

from robot.arm import catalog
from robot.arm.spec import SpecError
from robot.arm.split.export import surface
from robot.arm.vision.sockets import X, Y, Z, clamp

NAMES = ("upper", "lower", "depth")


def footprint(m):
    """Area of genuinely flat triangles at bench height, in square metres."""
    mesh = m.to_mesh64()
    triangles = mesh.vert_properties[mesh.tri_verts, :3]
    contact = triangles[np.max(abs(triangles[:, :, 2]), axis=1) < 1e-8]
    a, b, c = contact.transpose(1, 0, 2)
    return np.linalg.norm(np.cross(b - a, c - a), axis=1).sum() / 2


def on_table(cam):
    """Both complete ends must seat on their entire base with no rock or overhang below."""
    pair = cam.pair
    s = pair.socket
    shapes = {}
    for key, (m, color) in cam.parts.items():
        if key != "tube" and not key.startswith(("root ", "tip ")):
            continue
        part = pair.bench(m)
        if part.bounding_box()[2] < -1e-8:
            raise SpecError(f"{key} lifts a camera socket off the table")
        if key.endswith("socket") and (
            len(part.decompose()) != 1
            or footprint(part) < s.width * (s.seat + s.stop) - 1e-10
        ):
            raise SpecError(f"{key} has a disconnected print or incomplete base")
        shapes[key] = (part, color)
    return shapes


def write(loom, folder):
    """Keep the inspection scene in metres, individual trial meshes in mm."""
    scene = trimesh.Scene()
    y = 0
    s = loom.study.v.socket
    for name, cam in zip(NAMES, loom.cams, strict=True):
        shapes = on_table(cam)
        bounds = np.array([m.bounding_box() for m, _ in shapes.values()])
        offset = Y * (y - bounds[:, 1].min())
        y = offset[1] + bounds[:, 4].max() + s.width
        for key, (part, color) in shapes.items():
            label = f"{name} {key}"
            if key.endswith("socket"):
                model = surface(part, color)
                model.apply_scale(1000)
                model.export(folder / f"HOLD_{label.replace(' ', '_')}.stl")
            scene.add_geometry(
                surface(part.translate(offset), color), node_name=label, geom_name=label
            )
    scene.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, X))
    scene.export(folder / "alignment.glb")
    od = catalog.load().cameras.tube_od
    for extra in s.coupons:
        part = clamp(replace(s, allowance=extra))[0].translate(s.base * Z)
        surface(part, "218b9c").apply_scale(1000).export(
            folder / f"HOLD_fit_{1000 * (od + extra):.2f}.stl"
        )


def report(loom):
    s = loom.study.v.socket
    od = catalog.load().cameras.tube_od
    yield f"""## Tube alignment · trial dimensions

Assemble without boards on a flat plate as in alignment.glb. Both ends contact
Z=0, axes {1000 * s.base:g} above it. Press the tube ends against the shoulders.
Hold the flats down while taking up both M3 × {1000 * s.width:g} screws evenly.
Leave the split open. Stop at any sign of ovalisation. No torque is qualified.

Nominal tube OD {1000 * od:g}, trial bore {1000 * (od + s.allowance):g}, insertion {1000 * s.seat:g}
per end. Check a coupon against the actual stock and printer before choosing the fit.

| Support | Cut | Between mouths | Root flat mm² | Tip flat mm² | Solid PETG g |
|---|---:|---:|---:|---:|---:|"""
    for name, cam in zip(NAMES, loom.cams, strict=True):
        length = cam.pair.length
        shapes = on_table(cam)
        base = [
            footprint(shapes[side + " socket"][0]) * 1e6 for side in ("root", "tip")
        ]
        volume = sum(shapes[side + " socket"][0].volume() for side in ("root", "tip"))
        grams = 1000 * volume * loom.study.arm.materials["petg"].density
        yield f"| {name} | {length * 1000:g} | {(length - 2 * s.seat) * 1000:g} | {base[0]:.1f} | {base[1]:.1f} | {grams:.1f} |"
    yield ""
