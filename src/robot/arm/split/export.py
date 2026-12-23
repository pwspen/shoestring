"""Inspection meshes, flat profiles and an installed mass ledger, all HOLD."""

import json
from pathlib import Path

import numpy as np
import trimesh

from robot.arm import bowden, cad, mesh, platform, routing, sheet
from robot.arm.bank.detail import strand
from robot.arm.split import (
    bank,
    check,
    passive,
    pulley,
    shoulder,
    takeoff,
    tension,
    wrist,
)


def surface(obj, hexcolor, opacity=1):
    data = obj.to_mesh()
    tri = trimesh.Trimesh(
        vertices=data.vert_properties[:, :3], faces=data.tri_verts, process=False
    )
    tri.visual.face_colors = list(bytes.fromhex(hexcolor.lstrip("#"))) + [
        round(255 * opacity)
    ]
    return tri


def bank_views(arm, forearm, folder):
    """Crop the installed tube and show one populated seat on the common carrier."""
    rear, _ = bank.ends(arm)
    front = arm.split.closed_face[0] + arm.split.closed_face[1] / 2
    margin = 2 * arm.split.collar
    ring, single = trimesh.Scene(), trimesh.Scene()
    for part in forearm:
        if part.name == "tube":
            obj = (
                mesh._solid(part)
                .translate(-arm.split.height * bank.Z)
                .trim_by_plane(bank.X, rear - margin)
            )
            obj = obj.trim_by_plane(-bank.X, -front - margin)
        elif not part.name.startswith("external_"):
            obj = mesh._solid(part)
        else:
            continue
        color = arm.materials[part.material].color
        if "_keeper" in part.name:
            color = "#ed9c30"
        elif part.name.endswith("_sensor_space"):
            color = "#38bace"
        ring.add_geometry(surface(obj, color, part.opacity), node_name=part.name)
        if part.name.startswith(("bank1_", "bank_carrier")):
            single.add_geometry(surface(obj, color, part.opacity), node_name=part.name)
    for i, path in zip(bank.FEED_ORDER, wrist.leads(arm), strict=True):
        cord = strand(path[:3], arm.tendon.line / 2)
        for scene in [ring, single] if i == 0 else [ring]:
            scene.add_geometry(
                surface(cord, arm.materials["tendon"].color), node_name=f"feed{i + 1}"
            )
    for scene, name in ((ring, "bank"), (single, "station")):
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
    bank_views(
        arm,
        bodies["bank"]
        + list(passive.fixed(arm))
        + [p for p in bodies["elbow_hub"] if p.name == "tube"],
        folder,
    )
    # Portable in-app script without machine paths or material library writes.
    preview = cad._components(arm, bodies, hinges, cad.BASE, [], appearances=True)
    (folder / "assembly.json").write_text(
        json.dumps({"commands": preview["commands"]}) + "\n"
    )
    print("Portable assembly target", preview["expect"])
    # A smaller editable inspection document for memory-limited desktops.
    root = "elbow_hub"
    local = {k: bodies[k] for k in (root, "bank", "forearm", "carrier", "hand")}
    axes = [h for h in hinges if h.parent in local and h.child in local]
    module = cad._components(arm, local, axes, root, [], appearances=True)
    (folder / "forearm.json").write_text(
        json.dumps({"commands": module["commands"]}) + "\n"
    )
    print("Forearm assembly target", module["expect"])
    ledger = [
        "# Split arm · HOLD",
        "",
        "One row per installed CAD body. Screw groups, sensors and bought assemblies can be mass envelopes. Sensor spaces are provisional mass envelopes. Carrier includes wiring and retention. No order quantities.",
        "",
        "Pan platform · "
        + ", ".join(dict.fromkeys(item.part for item in platform.items(arm)))
        + ". See hardware/lift-study.md for the assembly order and bench anchors.",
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
                part.sheet.sheet.stock or part.sheet.sheet.name.startswith("split_")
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
            body = surface(
                mesh._solid(part), arm.materials[part.material].color, part.opacity
            )
            if part.printed:
                prints[name] = body
            assembly.add_geometry(
                body, node_name=name, geom_name=name, parent_node_name=link
            )
    for name, body in prints.items():
        body.copy().apply_scale(1000).export(folder / "prints" / f"HOLD_{name}.stl")
    (folder / "sheet" / "HOLD_landing_cheek.dxf").unlink(missing_ok=True)
    (folder / "sheet" / "HOLD_ground.dxf").unlink(missing_ok=True)
    # Remove superseded files from the previous moving carrier.
    for key in (
        "strike_collar",
        "wrist_collar",
        *(name.split(".", 1)[1] for name in prints if name.startswith("bank.bank")),
    ):
        (folder / "prints" / f"HOLD_forearm.{key}.stl").unlink(missing_ok=True)
        (folder / "prints" / f"HOLD_elbow_hub.{key}.stl").unlink(missing_ok=True)
    (folder / "prints" / "HOLD_elbow_hub.closed_strike.stl").unlink(missing_ok=True)
    # Retire only the old slide drawings generated by this exporter.
    (folder / "carriage.glb").unlink(missing_ok=True)
    for label in (
        "_rear_bulkhead",
        "_front_bulkhead",
        *(f"{i}_{part}" for i in range(1, 7) for part in ("carriage", "winder")),
    ):
        (folder / "prints" / f"HOLD_forearm.slide{label}.stl").unlink(missing_ok=True)
    tool = [p for p in tension.drive(arm, False, True) if p.name in tension.REMOVABLE]
    for p in tool:
        ledger.append(
            f"| removable service tool | {p.name} | {p.material} | {p.mass * 1000:.2f} |"
        )
    (folder / "bom.md").write_text("\n".join(ledger) + "\n")
    for name, lift, fold, pitch in (
        ("extended", 0, 0, 0),
        ("service", 0, 0, 0),
        ("folded", arm.split.lift, arm.split.command[1], arm.split.pitch),
    ):
        scene = assembly.copy()
        if name == "service":
            scene.graph.update(
                frame_from="turret",
                frame_to="turret.service_sleeve",
                matrix=trimesh.transformations.translation_matrix(
                    -tension.travel(arm) * bank.X
                ),
            )
            for p in tool:
                key = f"upper_arm.{p.name}"
                scene.add_geometry(
                    surface(mesh._solid(p), arm.materials[p.material].color),
                    node_name=key,
                    geom_name=key,
                    parent_node_name="upper_arm",
                )
        for link, (pos, rot) in check.frames(arm, hinges, lift, fold, pitch).items():
            mat = np.eye(4)
            mat[:3, :3] = rot.as_matrix()
            mat[:3, 3] = pos
            scene.graph.update(frame_to=link, matrix=mat)
        # The free follower and its eye turn with the elbow relative to lift.
        for part in (
            "reference_follower",
            "reference_flange",
            *(p.name for p in takeoff.trims(arm)),
        ):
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
        paths = [
            *(p - arm.links["forearm"].length * bank.X for p in wrist.leads(arm)),
            *routing.wrist_lines(arm, p, 0),
            *loops,
        ]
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
