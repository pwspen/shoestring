"""Generate the isolated finger assembly, cutaway and clearance report."""

from itertools import combinations

import numpy as np
import trimesh

from robot.arm.finger.geometry import Fixture
from robot.arm.finger.mechanics import Route
from robot.arm.finger.screen import cases, grid, housing, loads, measure, springs, sweep
from robot.arm.spec import SpecError


def view(parts, path, section=False):
    scene = trimesh.Scene()
    for name, solid in parts.items():
        if section and not (
            "wire" in name or "cord" in name or name == "knot allowance"
        ):
            solid = solid.trim_by_plane((0, 0, -1), 0)
            if solid.is_empty():
                continue
        m = solid.to_mesh()
        obj = trimesh.Trimesh(m.vert_properties[:, :3], m.tri_verts, process=False)
        color = "#78A9C8"
        for key, value in (
            ("wire", "#F28545"),
            ("cord", "#FFD44D"),
            ("knot allowance", "#FFD44D"),
            ("fork", "#355477"),
            ("stop", "#EA5364"),
            ("axle", "#92A2AB"),
            ("inlet", "#299C92"),
            ("outlet", "#299C92"),
            ("drum", "#299C92"),
        ):
            if key in name:
                color = value
        obj.visual.face_colors = trimesh.visual.color.hex_to_rgba(color)
        scene.add_geometry(obj, node_name=name)
    scene.export(path)


def exploded(parts, spacing):
    """Separate the root layers along the pin for inspection."""
    layers = {
        "axle": -5,
        "fork": 4,
        "stop": 4,
        "spacer": 2,
        "wire": 3,
        "cheek": 1,
        "collar": 5,
        "drum": 0,
    }
    for name, part in parts.items():
        if name.startswith("root "):
            key = name.split()[1]
            if key in layers:
                sign = -1 if name.endswith(" -1") else 1
                yield name, part.translate((0, 0, sign * layers[key] * spacing))


def collisions(parts):
    """Pairwise positive-volume checks. Ignore tessellation dust at line contact."""
    boxes = {k: np.asarray(m.bounding_box()).reshape(2, 3) for k, m in parts.items()}
    hits = []
    for a, b in combinations(parts, 2):
        low, high = boxes[a]
        start, end = boxes[b]
        if np.all(np.minimum(high, end) - np.maximum(low, start) > 1e-9):
            volume = (parts[a] ^ parts[b]).volume() * 1e9
            if volume > 0.001:
                hits.append(f"{a} / {b} ({volume:.4f} mm³)")
    return hits


def table(rows):
    def cell(value):
        return f"{value:.3f}" if isinstance(value, float) else str(value)

    return [
        "| " + " | ".join(rows[0]) + " |",
        "|" + "---|" * len(rows[0]),
        *["| " + " | ".join(map(cell, row.values())) + " |" for row in rows],
        "",
    ]


def write(arm, folder):
    folder.mkdir(parents=True, exist_ok=True)
    route = Route(arm)
    fixture = Fixture(route)
    count, gaps = sweep(route)
    width = 2 * (fixture.end + fixture.t.cap)
    poses = cases(route)
    hits = []
    for distal, angles in zip((False, True), grid(route), strict=True):
        joint = "bend" if distal else "root"
        for angle, parts in fixture.hinge_sweep(distal, angles):
            hits.extend(
                f"{joint} at {np.degrees(angle):g}° / {hit}"
                for hit in collisions(parts)
            )
    for name, (q, b) in poses.items():
        parts = dict(fixture.parts(q, b))
        for key, part in parts.items():
            if part.is_empty() or len(part.decompose()) != 1:
                raise SpecError(f"{name} / {key} is missing or disconnected")
        hits.extend(f"{name} / {hit}" for hit in collisions(parts))
        view(parts, folder / (name.replace(" ", "-") + ".glb"))
        if name == "pinch":
            view(parts, folder / "section.glb", True)
            view(dict(exploded(parts, fixture.end)), folder / "root-stack.glb")
    factors = housing(arm)
    lines = [
        "# Bench finger · HOLD",
        "",
        "Separate thumb fixture. No fabrication or powered closure. See hardware/finger-fixture.md for assumptions.",
        "",
        f"Across collars {width * 1000:.2f} mm. Adjacent finger pitch {2000 * arm.fingers.lane:.2f} mm.",
        "",
        "## Spring screen",
        "",
        "Single options use the original pocket depth. Paired values are per coil at thumb preload.",
        "",
        *table(springs(route)),
        "## Tendon",
        "",
        f"Centreline bend {1000 * route.r:.2f} mm. Path length uses the exported polyline. Moment arms use exact arcs.",
        "",
        *table(
            [
                dict(pose=name, **measure(route, *angles))
                for name, angles in poses.items()
            ]
        ),
        f"## Selected clearances across {count} angle pairs",
        "",
        *table([{"feature": k, "minimum_mm": v} for k, v in gaps.items()]),
        "## Solid overlaps above 0.001 mm³ in both hinge sweeps and five assemblies",
        "",
        *([f"- {hit}" for hit in hits] or ["None detected."]),
        "",
        "## Load bounds",
        "",
        f"Sliding coefficient {arm.tripod.friction:g}. Worst housing multipliers {factors[0]:.3f} thumb and {factors[1]:.3f} pair.",
        "Pair assumes two identical branches with lighter preload. Negative margins fail the screen.",
        "",
        *table(loads(route, factors)),
    ]
    (folder / "report.md").write_text("\n".join(lines))
    return {
        "report": str(folder / "report.md"),
        "overlaps": hits,
        "width_mm": width * 1000,
    }
