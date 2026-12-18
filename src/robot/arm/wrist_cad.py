"""Standalone SolidCraft neutral inspection, including the flexible paths.

Keep flexible bodies out of the articulated assembly: a rigid pipe would
stay behind as the palm moved, and the seats already budget their mass.
"""

import itertools
import json
import math
from dataclasses import replace

import numpy as np

from robot.arm import bowden, cad, claw, routing, sheet, tool, tripod


def inspection(arm, solid):
    """Show the last clamp length with the upper half of the tube cut away."""
    t = arm.tripod
    end = arm.links["forearm"].length - t.guide - t.fan
    length = t.fan
    if solid.name == "tube":
        outer, inner, _ = solid.size
        centre = (0.0, 0.0)
        section = sheet.Sheet(
            "cutaway",
            "",
            length,
            solid.density,
            outline=(
                (-outer, 0),
                (0, -outer),
                (outer, 0),
                (inner, 0),
                (0, -inner),
                (-inner, 0),
            ),
            arc_centres=(centre, centre, None, centre, centre, None),
        )

        return claw._profile(
            "tube", sheet.Placed(section, "YZ", end - length), solid.material
        )
    if solid.name.startswith("wrist_cord"):
        return replace(
            solid,
            at=(end - (length + t.pilot) / 2, *solid.at[1:]),
            size=(solid.size[0], length - t.pilot, 0),
        )
    return solid


def script(screen):
    arm = screen.arm
    t = arm.tripod
    steps = []
    bodies = {}
    volume = 0.0

    def add(name, material):
        bodies.setdefault(material, []).append(name)

    for link, solids in screen.bodies.items():
        if link not in ("forearm", "carrier", "hand", *tripod.DIGITS):
            continue
        origin = (0, 0, 0)
        if link == "forearm":
            origin = (-arm.links["forearm"].length, 0, 0)
        if link in screen.digits:
            origin = screen.digits[link].at
        for s in solids:
            if link == "forearm":
                if s.name not in screen.fork:
                    continue
                s = inspection(arm, s)
            name = f"{link}.{s.name}"
            add(name, s.material)
            steps.extend(cad._solid_steps(name, s, origin))
            volume += s.volume

    def pipe(name, material, diameter, normal, segments, length):
        nonlocal volume
        add(name, material)
        sketch = name + " path"
        steps.append(
            {
                "command": "sketch.create",
                "params": {
                    "plane": {"x_dir": [1, 0, 0], "y_dir": normal.tolist()},
                    "name": sketch,
                },
            }
        )

        def point(v):
            # Keep tangent continuity at the two arc junctions.
            return [round(q * cad.MM, 8) for q in (v[0], v @ normal)]

        ids = []
        arcs = lines = 0
        for segment in segments:
            pts = [point(v) for v in segment]
            if len(pts) == 2:
                steps.append({"command": "sketch.line", "params": {"points": pts}})
                lines += 1
                ids.append(f"l{lines}")
            else:
                steps.append(
                    {
                        "command": "sketch.arc.three_point",
                        "params": {"start": pts[0], "through": pts[1], "end": pts[2]},
                    }
                )
                arcs += 1
                ids.append(f"a{arcs}")
        steps.append({"command": "sketch.finish", "params": {}})
        steps.append(
            {
                "command": "solid.pipe",
                "params": {
                    "path_sketch": sketch,
                    "path": ids,
                    "diameter": diameter * cad.MM,
                    "operation": "new",
                    "name": name,
                    "body_name": name,
                },
            }
        )
        volume += math.pi * (diameter / 2) ** 2 * length

    loops = bowden.loop(arm, 0, 0)
    labels = tripod.DIGITS if screen.digits else tuple(f"Port {k}" for k in tool.PORTS)
    for digit, normal, path in zip(labels, loops.radial, loops.paths(5), strict=True):
        pipe(
            digit + " housing",
            "belt",
            t.housing_od,
            normal,
            [[path[0] - [t.ferrule_depth, 0, 0], path[0]], path[:3], path[2:]],
            t.housing + t.ferrule_depth,
        )
    leads = routing.fan(arm)
    paths = tripod.route(arm, 0, 0).paths(t.cord_bend)
    for name, lead, path in zip(tripod.CHANNELS[::2], leads[:3], paths, strict=True):
        radial = lead[0].copy()
        radial[0] = 0
        radial /= np.linalg.norm(radial)
        # The last cup turn is under 0.1 degree at neutral.
        end = path[-1] + [t.plate + t.cup_lip, 0, 0]
        length = np.linalg.norm(
            np.diff(np.vstack((lead, path[1:], end)), axis=0), axis=1
        ).sum()
        pipe(
            name,
            "urethane",
            arm.tendon.line,
            radial,
            [
                lead[:2],
                lead[[1, 7, 13]],
                lead[13:15],
                lead[[14, 20, 26]],
                path[[0, 6, 12]],
                [path[12], end],
            ],
            length,
        )
    leads = leads[3:]
    if screen.digits:
        leads.extend(routing.tails(arm))
    for i, path in enumerate(leads):
        for j, (a, b) in enumerate(itertools.pairwise(path)):
            name = f"Lead {i}.{j}"
            add(name, "urethane")
            length = math.dist(a, b)
            r = arm.tendon.line / 2
            steps.append(
                {
                    "command": "solid.cylinder",
                    "params": {
                        "name": name,
                        "body_name": name,
                        "base": cad._mm(a),
                        "axis": ((b - a) / length).tolist(),
                        "radius": r * cad.MM,
                        "height": length * cad.MM,
                        "operation": "new",
                    },
                }
            )
            volume += math.pi * r * r * length
    for i, (a, b) in enumerate(
        routing.couplers(arm, np.zeros(3)) if screen.digits else ()
    ):
        name = f"Release {tool.PORTS[i]}"
        add(name, "petg")
        steps.append(
            {
                "command": "solid.cylinder",
                "params": {
                    "name": name,
                    "body_name": name,
                    "base": cad._mm(a),
                    "axis": routing.unit(b - a).tolist(),
                    "radius": t.link_od * cad.MM / 2,
                    "height": t.link_length * cad.MM,
                    "operation": "new",
                },
            }
        )
        volume += math.pi * (t.link_od / 2) ** 2 * t.link_length
    for key, names in bodies.items():
        material = arm.materials[key]
        label = ("Routed tool " if screen.digits else "Routed wrist ") + key
        steps.extend(
            [
                {
                    "command": "material.create",
                    "params": {
                        "name": label,
                        "color": material.color,
                        "density_g_cm3": material.density / 1000,
                    },
                },
                {
                    "command": "material.assign",
                    "params": {"material": label, "bodies": names},
                },
            ]
        )
    return {
        "commands": steps,
        "expect": {
            "bodies": sum(map(len, bodies.values())),
            "volume_mm3": round(volume * cad.MM**3, 1),
        },
    }


def template(arm, folder):
    """Standalone mating coupon. Sketch coordinates are tool Y and Z."""
    part = tool.blank(arm)
    steps = cad._sheet_steps("Tool blank", sheet.Placed(part, "YZ", 0), (0, 0, 0))
    data = {
        "commands": steps,
        "expect": {"bodies": 1, "volume_mm3": part.mass / part.density * cad.MM**3},
    }
    (folder / "blank.json").write_text(json.dumps(data, indent=2) + "\n")
    (folder / "blank.dxf").write_text(sheet.dxf(part))
