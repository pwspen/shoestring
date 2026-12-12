"""Compile the spec to a SolidCraft command script: one component per link
holding its solids, materials with the spec's densities, and as-built
revolute joints named like the spec's, all at the zero pose in millimetres.

The script is a batch for SolidCraft's MCP `batch` tool or `solidcraft-cli
run`. It is regenerated from arm.toml, never edited: the TOML is the
parametric layer.
"""

import json
from pathlib import Path

from robot.arm import parts
from robot.arm.spec import Arm, Vec

BASE = "base"  # the grounded plate the turret pans on
PLATE = (0.20, 0.20, 0.01)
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
    outer, inner, length = (
        solid.size if solid.shape == "tube" else (solid.size[0], 0.0, solid.size[1])
    )
    axis = parts.AXES[solid.axis]

    def cylinder(radius: float, length: float) -> dict:
        base = list(centre)
        base[axis] -= length / 2
        return {
            "radius": round(radius * MM, 3),
            "height": round(length * MM, 3),
            "base": _mm(tuple(base)),  # type: ignore[arg-type]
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
    steps: list[dict] = []
    components: list[
        tuple[str, list[tuple[str, str]]]
    ] = []  # component, [(body, material)]
    materials: dict[str, tuple[str, float]] = {}  # name: (colour, g/cm³)

    alu = arm.materials["aluminium"].density
    plate = parts.Solid(
        "plate", "box", PLATE, (0, 0, -PLATE[2] / 2), "z", "aluminium", alu
    )
    origin: Vec = (0.0, 0.0, 0.0)
    expected_volume = 0.0
    for component, link in [(BASE, None)] + [
        (j.link, arm.link_of(j)) for j in arm.joints
    ]:
        bodies = []
        for solid in [plate] if link is None else parts.solids(arm, link):
            body = f"{component}.{solid.name}"
            steps += _solid_steps(body, solid, origin)
            material = _material(arm, solid)
            materials[material] = (
                arm.materials[solid.material].color,
                solid.density / 1000,
            )
            bodies.append((body, material))
            expected_volume += solid.volume
        components.append((component, bodies))
        if link:
            origin = tuple(origin[k] + link.end[k] for k in range(3))  # type: ignore[assignment]

    for name, (color, density) in sorted(materials.items()):
        params = {"name": name, "density_g_cm3": round(density, 4), "color": color}
        steps.insert(0, {"command": "material.create", "params": params})

    for component, bodies in components:
        steps.append(
            {
                "command": "component.create",
                "params": {"name": component, "activate": False},
            }
        )
        for material in sorted({m for _, m in bodies}):
            named = [b for b, m in bodies if m == material]
            steps.append(
                {
                    "command": "material.assign",
                    "params": {"bodies": named, "material": material},
                }
            )
        steps.append(
            {
                "command": "component.move_bodies",
                "params": {"bodies": [b for b, _ in bodies], "component": component},
            }
        )

    origin, parent = (0.0, 0.0, 0.0), BASE
    for joint in arm.joints:
        at = {
            "occurrence": f"{joint.link}:1",
            "point": _mm(origin),
            "z": list(joint.axis),
        }
        params = {
            "type": "revolute",
            "a": parent,
            "b": joint.link,
            "at": at,
            "limits": [list(joint.range)],
            "name": joint.name,
        }
        steps.append({"command": "joint.as_built", "params": params})
        link = arm.link_of(joint)
        origin = tuple(origin[k] + link.end[k] for k in range(3))  # type: ignore[assignment]
        parent = joint.link

    bodies = sum(len(b) for _, b in components)
    expect = {"volume_mm3": round(expected_volume * MM**3, 1), "bodies": bodies}
    return {"commands": steps, "expect": expect}


def write(arm: Arm, path: Path) -> dict:
    path.parent.mkdir(parents=True, exist_ok=True)
    out = script(arm)
    path.write_text(json.dumps(out, indent=1) + "\n")
    return out["expect"]
