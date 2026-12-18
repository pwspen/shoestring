"""Standalone SolidCraft neutral inspection, including the flexible paths.

Keep flexible bodies out of the articulated assembly: a rigid pipe would
stay behind as the palm moved, and the seats already budget their mass.
"""

import itertools
import json
import math
from dataclasses import replace

import numpy as np

from robot.arm import bowden, cad, claw, fairlead, routing, sheet, tool, tripod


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
            at=(end - (length) / 2, *solid.at[1:]),
            size=(solid.size[0], length, 0),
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

    def pipe(
        name, material, diameter, normal, segments, length, origin=None, tangent=None
    ):
        nonlocal volume
        add(name, material)
        sketch = name + " path"
        origin = np.zeros(3) if origin is None else origin
        tangent = np.array([1.0, 0, 0]) if tangent is None else tangent
        steps.append(
            {
                "command": "sketch.create",
                "params": {
                    "plane": {
                        "origin": cad._mm(origin),
                        "x_dir": tangent.tolist(),
                        "y_dir": normal.tolist(),
                    },
                    "name": sketch,
                },
            }
        )

        def point(v):
            # Keep tangent continuity at the two arc junctions.
            return [
                round(q * cad.MM, 8)
                for q in ((v - origin) @ tangent, (v - origin) @ normal)
            ]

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
    # Each circular segment has its own plane. Sweep from both ferrules
    # towards the tangent joins so the straight insertion can share a sketch.
    for j, arc in enumerate(loops.arcs):
        for i, (digit, path) in enumerate(zip(labels, arc.points(2), strict=True)):
            segments = [path]
            length = arc.radius[i, 0] * arc.turn[i, 0]
            if j in (0, 3):
                segments.insert(
                    0, [path[0] - arc.tangent[i] * t.ferrule_depth, path[0]]
                )
                length += t.ferrule_depth
            pipe(
                f"{digit} housing {j + 1}",
                "belt",
                t.housing_od,
                arc.normal[i],
                segments,
                length,
                path[0],
                arc.tangent[i],
            )
    leads = routing.fan(arm)
    route = tripod.route(arm, 0, 0)
    paths = route.paths(t.cord_bend)
    for name, lead, path, direction in zip(
        tripod.CHANNELS[::2], leads[:3], paths, route.v, strict=True
    ):
        if t.wide:
            # The sliding contact is a helix. Use the 3D chord representation
            # below, as a planar pipe would flatten it into the bar.
            leads.append(
                np.vstack((lead, path[1:-1], path[-1] + fairlead.land(t) * direction))
            )
            continue
        radial = lead[0].copy()
        radial[0] = 0
        radial /= np.linalg.norm(radial)
        # The neutral eye and bead lie in the same radial plane.
        end = path[-1] + fairlead.land(t) * direction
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
                lead[[1, 13, 25]],
                lead[25:27],
                lead[[26, 32, 38]],
                path[[0, 6, 12]],
                [path[12], end],
            ],
            length,
        )
    leads = leads[3:]
    for mouth, axis in zip(loops.end, loops.outlet, strict=True):
        leads.append([mouth + t.ferrule_depth * axis, mouth + t.socket * axis])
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
        label = ("Forkless tool " if screen.digits else "Forkless wrist ") + key
        # A standalone inspection can run even with a full desktop material
        # library. Flexible pipes duplicate mass already assigned at the seats,
        # so physical properties belong to the articulated arm export.
        steps.append(
            {
                "command": "appearance.assign",
                "params": {"name": label, "color": material.color, "bodies": names},
            }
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
