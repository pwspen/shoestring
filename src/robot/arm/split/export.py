"""Inspection meshes, flat profiles and an installed mass ledger, all HOLD."""

import json
from pathlib import Path

import numpy as np
import trimesh

from robot.arm import bowden, cad, mesh, routing, sheet
from robot.arm.bank.detail import strand
from robot.arm.split import bank, check, pulley, shoulder, wrist


def surface(obj, hexcolor):
    data = obj.to_mesh()
    tri = trimesh.Trimesh(
        vertices=data.vert_properties[:, :3], faces=data.tri_verts, process=False
    )
    tri.visual.face_colors = list(bytes.fromhex(hexcolor.lstrip("#"))) + [255]
    return tri


def bank_views(arm, forearm, folder):
    """Crop the installed tube for inspection. Keep the slide at mid stroke."""
    rear, front = bank.ends(arm)
    margin = 2 * arm.split.collar
    ring, single = trimesh.Scene(), trimesh.Scene()
    for part in forearm:
        if part.name == "tube":
            obj = mesh._solid(part).trim_by_plane(bank.X, rear - margin)
            obj = obj.trim_by_plane(-bank.X, -front - margin)
        elif part.name.startswith("slide"):
            obj = mesh._solid(part)
        else:
            continue
        color = arm.materials[part.material].color
        if "_keeper" in part.name:
            color = "#ed9c30"
        elif part.name.endswith("_guide"):
            color = "#38bace"
        ring.add_geometry(surface(obj, color), node_name=part.name)
        if part.name.startswith("slide1_"):
            single.add_geometry(surface(obj, color), node_name=part.name)
    for scene, name in ((ring, "bank"), (single, "carriage")):
        scene.apply_transform(
            trimesh.transformations.rotation_matrix(-np.pi / 2, bank.X)
        )
        scene.export(folder / f"{name}.glb")


def frame_view(arm, turret, folder):
    """Colour the new load path separately from the retained shaft and rib stack."""
    frame = trimesh.Scene()
    for part in turret:
        if part.name.startswith("bridge_"):
            colour = "#ee9935"
        elif part.name.startswith("upright") and part.wall:
            colour = "#2782ad"
        else:
            colour = arm.materials[part.material].color
        frame.add_geometry(surface(mesh._solid(part), colour), node_name=part.name)
    frame.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, bank.X))
    frame.export(folder / "shoulder.glb")


def write(arm, folder: Path):
    folder.mkdir(parents=True, exist_ok=True)
    for sub in ("prints", "sheet"):
        (folder / sub).mkdir(exist_ok=True)
    bodies, hinges = cad.assembly(arm, three_finger=True)
    (folder / "HOLD_upright_drill.dxf").write_text(
        sheet.dxf(shoulder.drill_drawing(arm))
    )
    frame_view(arm, bodies["turret"], folder)
    bank_views(arm, bodies["forearm"], folder)
    # Portable in-app script without machine paths or material library writes.
    preview = cad._components(arm, bodies, hinges, cad.BASE, [], appearances=True)
    (folder / "assembly.json").write_text(
        json.dumps({"commands": preview["commands"]}) + "\n"
    )
    print("Portable assembly target", preview["expect"])
    ledger = [
        "# Split arm · HOLD",
        "",
        "One row per installed CAD body. Screw groups, sensors and bought assemblies can be mass envelopes. No order quantities.",
        "",
        "| Link | Part | Material | g |",
        "|---|---|---|---:|",
    ]
    assembly = trimesh.Scene()
    prints = {
        "capstan_pinion": surface(
            pinion(arm, bodies["turret"]), arm.materials["petg"].color
        )
    }
    for link, group in bodies.items():
        for part in group:
            name = f"{link}.{part.name}"
            if part.sheet and (
                part.sheet.sheet.stock
                or part.sheet.sheet.name.startswith(("split_", "landing_"))
            ):
                profile = part.sheet.sheet
                (folder / "sheet" / f"HOLD_{profile.name}.dxf").write_text(
                    sheet.dxf(profile)
                )
            ledger.append(
                f"| {link} | {part.name} | {part.material} | {part.mass * 1000:.2f} |"
            )
            if part.name.startswith("external_"):
                continue
            body = surface(mesh._solid(part), arm.materials[part.material].color)
            if part.printed:
                prints[name] = body
            assembly.add_geometry(
                body, node_name=name, geom_name=name, parent_node_name=link
            )
    for name, body in prints.items():
        body.copy().apply_scale(1000).export(folder / "prints" / f"HOLD_{name}.stl")
    (folder / "bom.md").write_text("\n".join(ledger) + "\n")
    for name, lift, fold, pitch in (
        ("extended", 0, 0, 0),
        ("folded", arm.split.lift, arm.split.command[1], arm.split.pitch),
    ):
        scene = assembly.copy()
        for link, (pos, rot) in check.frames(arm, hinges, lift, fold, pitch).items():
            mat = np.eye(4)
            mat[:3, :3] = rot.as_matrix()
            mat[:3, 3] = pos
            scene.graph.update(frame_to=link, matrix=mat)
        # The free follower and its eye turn with the elbow relative to lift.
        for part in ("reference_follower", "reference_flange"):
            scene.graph.update(
                frame_from="upper_arm",
                frame_to=f"upper_arm.{part}",
                matrix=trimesh.transformations.rotation_matrix(
                    np.radians(fold), bank.Y
                ),
            )
        p = np.radians(pitch)
        for wheel, delta in pulley.translations(arm, p, 0).items():
            scene.graph.update(
                frame_to=f"forearm.{wheel}",
                frame_from="forearm",
                matrix=trimesh.transformations.translation_matrix(delta),
            )
        loops = bowden.loop(arm, p, 0, jointed=True).paths()
        paths = [*wrist.feeds(arm), *routing.wrist_lines(arm, p, 0), *loops]
        for i, path in enumerate(paths):
            cord = i < len(paths) - len(loops)
            radius = (arm.tendon.line if cord else arm.tripod.housing_od) / 2
            path = path[
                np.r_[True, np.linalg.norm(np.diff(path, axis=0), axis=1) > 1e-9]
            ]
            m = strand(path + [arm.links["forearm"].length, 0, 0], radius)
            scene.add_geometry(
                surface(m, arm.materials["tendon"].color if cord else "#9567cb"),
                node_name=f"route{i}",
                parent_node_name="forearm",
            )
        # glTF is Y up. Assembly coordinates stay in metres.
        scene.apply_transform(
            trimesh.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0])
        )
        scene.export(folder / f"{name}.glb")


def wrist_plot(rows, folder):
    """Worst pinch mass over sampled tilts for each roll position."""
    limits = {}
    for _, _, roll, kg in rows:
        limits[roll] = min(kg, limits.get(roll, np.inf))
    rolls = sorted(limits)
    values = [float(limits[r]) if np.isfinite(limits[r]) else None for r in rolls]
    spec = {
        "title": "Static wrist tension limit at horizontal reach · HOLD",
        "kind": "line",
        "x": {"label": "Forearm roll (degrees)", "values": rolls},
        "y": {"label": "Point load at pinch (kg)"},
        "series": [
            {"name": "Worst sampled wrist pose", "y": values},
            {"name": "1 kg comparison load", "y": [1] * len(rolls)},
        ],
    }
    (folder / "wrist-load.plot.json").write_text(
        json.dumps(spec, allow_nan=False) + "\n"
    )


def pinion(arm, turret):
    """One continuous trial print from the installed sleeve and both journals."""
    c = arm.capstan
    pieces = {
        p.name: p
        for p in turret
        if p.name.startswith("elbow_pinion_journal") or p.name == "elbow_capstan_pinion"
    }
    centre = np.array(pieces["elbow_capstan_pinion"].at)
    blank = mesh._solid(pieces.pop("elbow_capstan_pinion")).translate(-centre)
    for part in pieces.values():
        blank += mesh._solid(part).translate(-centre)
    half = c.width / 2 + c.pitch
    y = np.linspace(-half, half, 1 + int(np.ceil(2 * half / c.pitch * 128)))
    angle = 2 * np.pi * (y + half) / c.pitch
    radius = c.pinion - c.cord / 2 + c.groove_radius
    path = np.column_stack((radius * np.cos(angle), y, -radius * np.sin(angle)))
    return blank - strand(path, c.groove_radius)
