"""SolidCraft stack, coloured GLBs and separate fit STLs."""

import json
import math

import trimesh

from robot.arm.bank.cartridge import cartridge
from robot.arm.bank.detail import detailed
from robot.arm.bank.fit import box
from robot.arm.bank.frame import frame
from robot.arm.spec import SpecError

VARIABLE = ("Winder", "Tendon")


def instance_name(name, station):
    """SolidCraft names fixed parts and the first pattern member as drawn."""
    if station and name in VARIABLE:
        return f"{name}_{station:02}"
    return f"{name} ({station})" if station > 1 else name


def pitch_label(pitch):
    """Keep distinct fractional diameters distinct in mesh and file names."""
    return str(pitch * 1000).removesuffix(".0")


def stack(fixed, l, station):
    count = l.bank.count
    common = [p for p in station if p.name not in VARIABLE]
    steps = [s for p in fixed + common for s in p.steps]
    steps.append(
        {
            "command": "solid.pattern.circular",
            "params": {
                "axis": "Z",
                "count": count,
                "angle": 360,
                "join": False,
                "bodies": [body.name for body in common],
                "name": "Identical cartridges",
            },
        }
    )
    colors = {}
    for p in fixed:
        colors.setdefault(p.color, []).append(p.name)
    for i in range(count):
        for p in common:
            colors.setdefault(p.color, []).append(instance_name(p.name, i + 1))
        channel = l.channel(i)
        suffix = f"_{i + 1:02}"
        names = []
        for p in cartridge(channel, l.stroke / 2, channel.turns / 2, suffix):
            if p.name.endswith(suffix):
                steps.extend(p.steps)
                names.append(p.name)
                colors.setdefault(p.color, []).append(p.name)
        if i:
            steps.append(
                {
                    "command": "solid.move",
                    "params": {
                        "name": f"Station {i + 1}",
                        "bodies": names,
                        "axis": [0, 0, 1],
                        "angle": i * l.step,
                    },
                }
            )
    steps.extend(
        {"command": "appearance.assign", "params": {"color": color, "bodies": names}}
        for color, names in colors.items()
    )
    return steps, colors


def script(model):
    steps, _ = stack(model.fixed, model.layout, model.stations[0])
    groups = {}
    for body, material, color, density in model.cad_materials():
        groups.setdefault((material, color, density), []).append(body)
    for (material, color, density), bodies in groups.items():
        params = {"name": material, "density_g_cm3": density, "color": color}
        steps.append({"command": "material.create", "params": params})
        steps.append(
            {
                "command": "material.assign",
                "params": {"material": material, "bodies": bodies},
            }
        )
    steps.extend(
        [
            {"command": "view.isometric", "params": {}},
            {"command": "view.fit", "params": {}},
        ]
    )
    return {"commands": steps}


def mesh(solid):
    raw = solid.to_mesh()
    return trimesh.Trimesh(raw.vert_properties[:, :3], raw.tri_verts)


def views(folder, model):
    l, fixed = model.layout, model.fixed
    channels = [l.channel(i) for i in range(l.bank.count)]
    distinct = {m.pitch: m for m in channels}
    station = model.stations[0]
    files = []

    def save(name):
        path = folder / name
        files.append(path)
        return path

    save("bank.json").write_text(json.dumps(script(model), indent=1) + "\n")
    colors = {p.name: p.color for p in [*fixed, *station]}

    def insert(scene, name, part, index=None, pitch=None):
        key = name if index is None else f"{index + 1:02} {name}"
        geometry = f"{name} {pitch_label(pitch)}mm" if pitch is not None else name
        rotation = trimesh.transformations.rotation_matrix(
            math.radians(l.step * (index or 0)), [0, 0, 1]
        )
        if geometry in scene.geometry:
            scene.graph.update(frame_to=key, geometry=geometry, matrix=rotation)
            return
        geom = mesh(part)
        geom.visual.face_colors = trimesh.visual.color.hex_to_rgba(colors[name])
        geom.apply_scale(0.001)
        scene.add_geometry(geom, geom_name=geometry, node_name=key, transform=rotation)

    def assembly(fraction):
        scene = trimesh.Scene()
        for body in fixed:
            insert(scene, body.name, body.solid)
        samples = {}
        for pitch, m in distinct.items():
            travel, turns = m.stroke * fraction, m.turns * fraction
            samples[pitch] = detailed(m, travel, turns, cartridge(m, travel, turns))
        for i, m in enumerate(channels):
            for name, part in samples[m.pitch].items():
                insert(scene, name, part, i, m.pitch if name in VARIABLE else None)
        return scene, samples

    scene, samples = assembly(0.5)
    scene.export(save("open.glb"))
    for fraction, name in [(0, "relaxed"), (1, "loaded")]:
        pose, _ = assembly(fraction)
        pose.export(save(name + ".glb"))
        if fraction == 0:
            pose.delete_geometry(["PCB_bolt"])
            for key in list(pose.graph.nodes_geometry):
                transform, geometry = pose.graph[key]
                if geometry in {"Hall", "Board"}:
                    lifted = transform.copy()
                    lifted[2, 3] += -0.030 if l.parallel else 0.030
                    pose.graph.update(frame_to=key, geometry=geometry, matrix=lifted)
            pose.export(save("service.glb"))

    def stl(name, m):
        part = mesh(m)
        if not part.is_volume or part.body_count != 1:
            raise SpecError(f"{name} is not a single printable body")
        part.apply_translation(-part.bounds[0])
        part.export(save(name + ".stl"))

    nose, retainer, pcb = fixed[:3]
    if not l.parallel:
        stl("nose", nose.solid)
        stl("flange-fit", next(p.solid for p in fixed if p.name == "Roll_flange"))
        stl("retainer", retainer.solid.rotate((180, 0, 0)))
    stl("board-template", pcb.solid)
    solids = samples[channels[0].pitch]
    stl("fork", solids["Fork"].rotate((180, 0, 0)))
    stl("idler", solids["Idler"].rotate((90, 0, 0)))

    def untilt(m):
        rotation = (0, 0, 90) if l.parallel else (0, -l.angle, 0)
        return m.translate((-l.origin, 0, -l.station)).rotate(rotation)

    for pitch, parts in samples.items():
        stl(f"drum-{pitch_label(pitch)}mm", untilt(parts["Winder"]).rotate((0, 90, 0)))
    stl("keeper", untilt(solids["Keeper"]).rotate((-90, 0, 0)))
    stl("slide", untilt(solids["Slide"]).rotate((-90, 0, 0)))
    # Same straight edge and rear datum on all three pieces for bench clamping.
    cut = box(8, -28, -1, 100, 50, l.bank.length * 1000 + 2)
    if l.parallel:
        from robot.arm.bank.base import plate
        from robot.arm.bank.parallel import board
        from robot.arm.sheet import dxf

        stl("guide-frame", retainer.solid)
        stl(
            "tube-clamp",
            next(p for p in fixed if p.name == "Tube_clamp").solid.rotate((180, 0, 0)),
        )
        save("nose.dxf").write_text(dxf(plate(l)))
        save("board.dxf").write_text(dxf(board(l)))
        # Section through both parallel axes exposes the nested rail, tie,
        # spring, stop shoulders and magnet seat in one view.
        cut = box(8, -40, -20, 64, 52, 175)
        section = box(0, -l.u, -20, 75, 40, 175)
        for fraction, label in ((0, "relaxed"), (1, "loaded")):
            view = trimesh.Scene()
            m = channels[0]
            travel, turns = m.stroke * fraction, m.turns * fraction
            parts = detailed(m, travel, turns, cartridge(m, travel, turns))
            for part in fixed:
                insert(view, part.name, part.solid ^ section)
            for name, part in parts.items():
                if name in {
                    "Outlet",
                    "Tendon",
                    "Fork",
                    "Axle",
                    "Bearing",
                    "Idler",
                }:
                    continue
                shown = part ^ section
                if not shown.is_empty():
                    insert(view, name, shown)
            view.export(save("section-" + label + ".glb"))
    if l.parallel:
        stl("test-guide", retainer.solid ^ cut)
    else:
        nose, ring, pcb = frame(l, single=True)
        stl("test-nose", nose.solid ^ cut)
        stl("test-retainer", (ring.solid ^ cut).rotate((180, 0, 0)))
    stl("test-pcb", pcb.solid ^ cut)
    return files
