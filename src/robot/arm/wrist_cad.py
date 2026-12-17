"""Standalone SolidCraft neutral inspection, including the flexible paths.

Keep flexible bodies out of the articulated assembly: a rigid pipe would
stay behind as the palm moved, and the seats already budget their mass.
"""

import math

import numpy as np

from robot.arm import bowden, cad, tripod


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
            if link == "forearm" and (s.name not in screen.fork or s.name == "tube"):
                continue
            name = f"{link}.{s.name}"
            add(name, s.material)
            steps.extend(cad._solid_steps(name, s, origin))
            volume += s.volume
    for name, (start, end) in zip(
        tripod.CHANNELS[::2], tripod.spans(arm, 0, 0), strict=True
    ):
        add(name, "urethane")
        length = end[0] - start[0]
        r = arm.tendon.line / 2
        steps.append(
            {
                "command": "solid.cylinder",
                "params": {
                    "radius": r * cad.MM,
                    "height": length * cad.MM,
                    "base": cad._mm(start),
                    "axis": "X",
                    "operation": "new",
                    "body_name": name,
                    "name": name,
                },
            }
        )
        volume += math.pi * r * r * length
    paths, _ = bowden.routes(t, 0, 0, samples=3)
    for digit, path in zip(tripod.DIGITS, paths, strict=True):
        name = digit + " housing"
        add(name, "belt")
        normal = path[0].copy()
        normal[0] = 0
        normal /= np.linalg.norm(normal)
        first, through, last = [cad._mm((pt[0], pt @ normal)) for pt in path]
        sketch = name + " path"
        steps.extend(
            [
                {
                    "command": "sketch.create",
                    "params": {
                        "plane": {"x_dir": [1, 0, 0], "y_dir": normal.tolist()},
                        "name": sketch,
                    },
                },
                {
                    "command": "sketch.arc.three_point",
                    "params": {"start": first, "through": through, "end": last},
                },
                {"command": "sketch.finish", "params": {}},
                {
                    "command": "solid.pipe",
                    "params": {
                        "path_sketch": sketch,
                        "path": ["a1"],
                        "diameter": t.housing_od * cad.MM,
                        "operation": "new",
                        "name": name,
                        "body_name": name,
                    },
                },
            ]
        )
        volume += math.pi * (t.housing_od / 2) ** 2 * t.housing
    for key, names in bodies.items():
        material = arm.materials[key]
        label = "Study " + key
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
