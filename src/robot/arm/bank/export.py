"""Standard forearm station pattern and mesh export."""

import trimesh

VARIABLE = ("Winder", "Tendon")


def instance_name(name, station):
    """SolidCraft names fixed parts and the first pattern member as drawn."""
    if station and name in VARIABLE:
        return f"{name}_{station:02}"
    return f"{name} ({station})" if station > 1 else name


def stack(model):
    fixed, l, station = model.fixed, model.layout, model.stations[0]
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
        for p in model.variable(channel, suffix):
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


def mesh(solid):
    raw = solid.to_mesh()
    return trimesh.Trimesh(raw.vert_properties[:, :3], raw.tri_verts)
