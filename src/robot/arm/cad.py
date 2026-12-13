"""Compile the spec to a SolidCraft command script: one component per body
holding its solids, materials with the spec's densities, and as-built
revolute joints named like the spec's (rod drives as real closed loops), all
at the zero pose in millimetres.

The script is a batch for SolidCraft's MCP `batch` tool or `solidcraft-cli
run`. It is regenerated from arm.toml, never edited: the TOML is the
parametric layer.
"""

import json
from pathlib import Path

from robot.arm import parts
from robot.arm.spec import Arm, Vec

BASE = parts.WORLD  # the grounded plate the turret pans on
PLATE = (0.20, 0.20, 0.01)
# A lime cross on the floor under the plate, 1 m out from the base centre each
# way, to judge reach and scale by. Not part of the arm, so not in arm.toml.
FLOOR_LINE = (2.0, 0.01, 0.001)  # length, width, thickness
FLOOR_MATERIAL = ("floor line", "#32cd32", 1.0)  # name, colour, g/cm³
MM = 1000.0


def _mm(v: tuple[float, ...]) -> list[float]:
    return [round(x * MM, 3) for x in v]


def _solid_steps(body: str, solid: parts.Solid, origin: Vec) -> list[dict]:
    """Primitive steps making `solid` as `body`, in world mm."""
    centre = tuple(origin[k] + solid.at[k] for k in range(3))
    common = {"body_name": body, "operation": "new", "name": body}
    if solid.shape == "box":
        x, y, z = _mm(solid.size)
        params = {"length": x, "width": y, "height": z, "center": _mm(centre)}
        return [{"command": "solid.box", "params": params | common}]
    outer, inner, length = solid._round
    axis = parts.AXES[solid.axis]

    def cylinder(radius: float, length: float) -> dict:
        base = list(centre)
        base[axis] -= length / 2
        return {
            "radius": round(radius * MM, 3),
            "height": round(length * MM, 3),
            "base": _mm(tuple(base)),
            "axis": solid.axis.upper(),
        }

    steps = [{"command": "solid.cylinder", "params": cylinder(outer, length) | common}]
    if inner:
        bore = cylinder(inner, length + 0.002)
        bore |= {"operation": "cut", "targets": [body], "name": f"{body} bore"}
        steps.append({"command": "solid.cylinder", "params": bore})
    return steps


def _material(arm: Arm, solid: parts.Solid) -> str:
    """A CAD material per distinct density, so a lump keeps its set mass."""
    nominal = arm.materials[solid.material].density
    if abs(solid.density - nominal) < 1e-6:
        return f"arm {solid.material}"
    return f"arm {solid.material} {solid.density / 1000:.3f}"


def script(arm: Arm) -> dict:
    bodies, hinges = parts.assembly(arm, closed=True)
    alu = arm.materials["aluminium"].density
    plate = parts.Solid(
        "plate", "box", PLATE, (0, 0, -PLATE[2] / 2), "z", "aluminium", alu
    )
    bodies = {BASE: [plate]} | bodies
    length, width, thick = FLOOR_LINE
    floor = [
        parts.Solid(name, "box", size, (0, 0, -PLATE[2] - thick / 2), "z", "", 0.0)
        for name, size in (
            ("floor x", (length, width, thick)),
            ("floor y", (width, length, thick)),
        )
    ]

    # Where each body's frame sits at the zero pose: along the tree's hinges.
    origins: dict[str, Vec] = {BASE: (0.0, 0.0, 0.0)}
    for h in hinges:
        if not h.closes:
            at, child_at = origins[h.parent], h.child_at
            origins[h.child] = tuple(at[k] + h.at[k] - child_at[k] for k in range(3))  # type: ignore[assignment]

    steps: list[dict] = []
    materials: dict[str, tuple[str, float]] = {}  # name: (colour, g/cm³)
    assigned: dict[str, list[tuple[str, str]]] = {}  # component: [(body, material)]
    volume = 0.0
    for component, solids in bodies.items():
        assigned[component] = []
        for solid in solids:
            body = f"{component}.{solid.name}"
            steps += _solid_steps(body, solid, origins[component])
            material = _material(arm, solid)
            materials[material] = (
                arm.materials[solid.material].color,
                solid.density / 1000,
            )
            assigned[component].append((body, material))
            volume += solid.volume
    name, color, density = FLOOR_MATERIAL
    materials[name] = (color, density)
    for solid in floor:
        body = f"{BASE}.{solid.name}"
        steps += _solid_steps(body, solid, origins[BASE])
        assigned[BASE].append((body, name))
        volume += solid.volume
    for name, (color, density) in sorted(materials.items()):
        params = {"name": name, "density_g_cm3": round(density, 4), "color": color}
        steps.insert(0, {"command": "material.create", "params": params})

    for component, named in assigned.items():
        steps.append(
            {
                "command": "component.create",
                "params": {"name": component, "activate": False},
            }
        )
        for material in sorted({m for _, m in named}):
            bodies_of = [b for b, m in named if m == material]
            steps.append(
                {
                    "command": "material.assign",
                    "params": {"bodies": bodies_of, "material": material},
                }
            )
        steps.append(
            {
                "command": "component.move_bodies",
                "params": {"bodies": [b for b, _ in named], "component": component},
            }
        )

    # Joints at the zero pose first, limits after: a limit that excludes zero
    # moves the part, and a loop must be closed before anything moves.
    for h in hinges:
        point = tuple(origins[h.parent][k] + h.at[k] for k in range(3))
        at = {"occurrence": f"{h.child}:1", "point": _mm(point), "z": list(h.axis)}
        params = {
            "type": "revolute",
            "a": h.parent,
            "b": h.child,
            "at": at,
            "name": h.name,
        }
        steps.append({"command": "joint.as_built", "params": params})
    for h in hinges:
        if h.range:
            params = {"joint": h.name, "min": h.range[0], "max": h.range[1]}
            steps.append({"command": "joint.limits", "params": params})

    expect = {
        "volume_mm3": round(volume * MM**3, 1),
        "bodies": sum(map(len, bodies.values())) + len(floor),
    }
    return {"commands": steps, "expect": expect}


def write(arm: Arm, path: Path) -> dict:
    """Write the script to `path`; running it saves the design the GUI opens
    beside it, as `.sc` (the script itself is not a design file)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    out = script(arm)
    design = str(path.resolve().with_suffix(".sc"))
    save = {"path": design, "overwrite": True}
    out["commands"].append({"command": "file.save_as", "params": save})
    path.write_text(json.dumps(out, indent=1) + "\n")
    return out["expect"]
