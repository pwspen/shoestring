"""Rigid inspection snapshots. Fuse each TPU piece before exporting the scene."""

from itertools import combinations

import numpy as np
import trimesh

from robot.arm.paddle import geometry as g
from robot.arm.paddle.model import X
from robot.arm.split.export import surface


def parts(screen, name, pose):
    s = screen.s
    yield "frame", screen.fixed[0], "344964"
    yield "palm", screen.fixed[1], "f3ac47"
    for i, label in enumerate(("thumb", "fork")):
        yield label + " axle", g.axle(s, i), "bccada"
        pivot = screen.pivots[i]
        yield label + " paddle", pivot, "6584a4"
        body = g.heel(s, pose, i)
        for lane in [1, -1] if i else [0]:
            for m in screen.branch(pose, lane):
                body += m
        # Match the tessellated journal exactly at the sliding return strip.
        yield label + " TPU", body - pivot, "1cb5a4" if i else "50d6d2"
    if name == "wrap":
        yield (
            "dowel",
            g.pin((s.pin + s.p.wrap, 0, 0), s.f.sample[1], 4 * s.rail_z),
            "bd8366",
        )


def checked_model(name, parts):
    """Check the posed parts before material assignment and GLB conversion."""
    model = trimesh.Scene()
    shapes = list(parts)
    for (a, m, _), (b, n, _) in combinations(shapes, 2):
        if (m ^ n).volume() > 1e-12:
            raise ValueError(f"{name}: {a} overlaps {b}")
    for label, m, color in shapes:
        if m.volume() <= 0 or len(m.decompose()) != 1:
            raise ValueError(f"{name}: disconnected {label}")
        mesh = surface(m, color)
        material = trimesh.visual.material.PBRMaterial(
            baseColorFactor=mesh.visual.main_color,
            metallicFactor=0,
            roughnessFactor=0.65,
        )
        mesh.visual = trimesh.visual.TextureVisuals(material=material)
        model.add_geometry(mesh, node_name=label, geom_name=label)
    return model


def scene(screen, name, pose, *, guides=False):
    model = checked_model(name, parts(screen, name, pose))
    if guides:
        add_guides(screen, model, pose)
    model.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, X))
    return model


def write(screen, folder):
    folder.mkdir(parents=True, exist_ok=True)
    group = trimesh.Scene()
    for i, (name, pose) in enumerate(screen.s.poses().items()):
        model = scene(screen, name, pose)
        model.export(folder / f"{name}.glb")
        # Two rows of three. Keep all snapshots at the same scale.
        pitch = 2 * (screen.s.f.proximal + screen.s.f.distal + screen.s.f.offset)
        shift = np.array([pitch * (i % 3), 0, pitch * (i // 3)])
        for label, m in model.geometry.items():
            key = f"{name} {label}"
            group.add_geometry(m.apply_translation(shift), node_name=key, geom_name=key)
    group.export(folder / "poses.glb")
    scene(screen, "fist", screen.s.fist, guides=True).export(folder / "guides.glb")


def add_guides(screen, model, q):
    """Inspect the straight input leads and the assumed web offsets at fist."""
    from robot.arm.bank.detail import strand
    from robot.arm.paddle import drive

    s = screen.s
    radius = s.arm.tendon.line / 2
    for name, path in drive.offsets(s, q):
        color = "ec547a" if name.endswith("spread") else "ffcb36"
        model.add_geometry(
            surface(strand(path, radius), color), node_name=name, geom_name=name
        )
    for i, (face, contact, direction) in enumerate(drive.leads(s)):
        name = ("thumb", "pair", "spread")[i]
        line = strand([face, contact], radius)
        at = face + (s.f.link_open[i] - drive.motion(s, q)[i]) * direction
        half = s.arm.tripod.link_length / 2 * direction
        collar = strand([at - half, at + half], s.arm.tripod.link_od / 2)
        key = name + " inlet"
        model.add_geometry(
            surface(line + collar, "ec547a" if i == 2 else "ffcb36"),
            node_name=key,
            geom_name=key,
        )
