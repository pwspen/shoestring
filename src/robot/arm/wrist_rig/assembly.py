"""Assembled meshes and fit checks, including the spring and wrapped line."""

from itertools import combinations, product

import manifold3d as mf
import numpy as np
import trimesh

from robot.arm import winch
from robot.arm.winch import mesh
from robot.arm.wrist_rig import base, drive, route


def sweep(points, normals, sides, radius):
    """Closed wire through oriented rings. No external path mesher needed."""
    phase = np.arange(16) * np.pi / 8
    rings = points[:, None, :] + radius * (
        normals[:, None, :] * np.cos(phase)[None, :, None]
        + sides[:, None, :] * np.sin(phase)[None, :, None]
    )
    i = np.arange(16 * (len(points) - 1))
    j = i + 1 - 16 * (i % 16 == 15)
    cap = np.arange(1, 15)
    a = np.column_stack((cap * 0, cap, cap + 1))
    faces = np.vstack(
        (
            np.column_stack((i, j, i + 16)),
            np.column_stack((j, j + 16, i + 16)),
            a[:, ::-1],
            a + len(i),
        )
    )
    return mf.Manifold(
        mf.Mesh(rings.reshape(-1, 3).astype(np.float32), faces.astype(np.uint32))
    )


def cord(d):
    x, z = route.path(d).T
    points = np.column_stack((x, x * 0, z))
    tangents = np.diff(points, axis=0)
    tangents /= np.linalg.norm(tangents, axis=1)[:, None]
    tangent = np.vstack((tangents[0], tangents)) + np.vstack((tangents, tangents[-1]))
    tangent /= np.linalg.norm(tangent, axis=1)[:, None]
    tangent[0] = [0, 0, 1]
    sides = np.tile([0, 1, 0], (len(x), 1))
    return sweep(points, np.cross(sides, tangent), sides, 1)


def coil(d, spring):
    # Illustrative helix. Clearance is checked with the full annular envelope.
    t = np.linspace(0, 12 * np.pi, 241)
    radius = (spring.outer - spring.wire) / 2
    x = np.linspace(
        route.SEAT + spring.wire / 2, route.SHOE - d - spring.wire / 2, len(t)
    )
    normal = np.column_stack((x * 0, np.cos(t), np.sin(t)))
    points = normal * radius + np.column_stack((x, x * 0, x * 0 + route.MID))
    return sweep(points, normal, np.tile([-1, 0, 0], (len(x), 1)), spring.wire / 2)


def frame(extra):
    parts = {
        "tower": base.tower(),
        "backer": base.backer(),
        **dict(base.pedestal(extra)),
    }
    if extra:
        parts.update(base.extension())
    return parts


def mounts():
    return dict([*base.load_stack(), *drive.hardware()])


def station(parts, angle):
    """Only the drives and load cells in odd sectors sit on the lower tier."""
    dz = -base.DROP if angle % 120 else 0
    return {
        name: base.turn(part, angle).translate((0, 0, dz))
        for name, part in parts.items()
    }


def wrap():
    t = np.linspace(0, winch.NEUTRAL, 300)
    phase, depth = winch.path(t)
    phase -= winch.path(winch.NEUTRAL)[0]
    normal = np.column_stack((t * 0, -np.cos(phase), np.sin(phase)))
    points = normal * winch.RADIUS + np.column_stack(
        (drive.FRONT + winch.HORN_FACE - depth, t * 0 + drive.Y, t * 0 + drive.Z)
    )
    return sweep(points, normal, np.tile([1, 0, 0], (len(t), 1)), 1)


def slide(parts, d):
    return {"moving " + n: m.translate((-d, 0, 0)) for n, m in parts.items()}


def check_pairs(pairs):
    for (a, one), (b, two) in pairs:
        u, v = one.bounding_box(), two.bounding_box()
        if any(u[i] >= v[i + 3] or u[i + 3] <= v[i] for i in range(3)):
            continue
        overlap = (one ^ two).volume()
        if overlap > 1e-4:
            raise ValueError(f"{a} hits {b} by {overlap:.5g} mm³")


def check(frame_parts, mounts, fixed, moving, spring):
    """Check each fixed assembly. Modules repeat in independent 60° sectors."""
    spring.check()
    shared = dict(frame_parts)
    extra = "second plate" in shared
    for angle in base.ALL if extra else base.STATIONS:
        for name, part in station(mounts, angle).items():
            shared[f"{angle} {name}"] = part
        for name, part in fixed.items():
            shared[f"{angle} {name}"] = base.turn(base.raise_module(part), angle)
        drop = base.DROP if angle % 120 else 0
        shared[f"{angle} lead"] = base.turn(drive.lead(winch.NEUTRAL, drop), angle)
    check_pairs(combinations(shared.items(), 2))
    # A full swept envelope checks all drum phases against external hardware.
    # The centerline, horn and screws rotate with the drum or meet its groove.
    envelope = base.radial(
        drive.Y, drive.Z, drive.FRONT + winch.HORN_FACE - winch.HEIGHT, 18, winch.HEIGHT
    )
    for angle in base.ALL if extra else base.STATIONS:
        swept = station({"swept drum": envelope}, angle)["swept drum"]
        excluded = {f"{angle} {name}" for name in ("lead", "drum", "horn")}
        check_pairs(
            ((f"{angle} swept drum", swept), (name, part))
            for name, part in shared.items()
            if name not in excluded and not name.startswith(f"{angle} horn screw")
        )
    check_pairs(combinations(moving.items(), 2))
    gap = shared["tower"].min_gap(mounts["beam"], 2)
    if gap < 0.8:
        raise ValueError(f"Beam clearance {gap} mm")
    # Check both lead lengths against the matching drum phase and neighbours.
    for angle in (0, 60) if extra else (0,):
        drop = base.DROP if angle else 0
        obstacles = [
            (n, m)
            for n, m in shared.items()
            if n not in (f"{angle} lead", f"{angle} drum")
        ]
        for turns in np.linspace(
            winch.NEUTRAL - drive.SWING, winch.NEUTRAL + drive.SWING, 9
        ):
            line = base.turn(drive.lead(turns, drop), angle)
            drum = base.turn(drive.drum_pose(drive.drum(), turns), angle).translate(
                (0, 0, -drop)
            )
            check_pairs(product([("lead", line)], [("drum", drum), *obstacles]))
    if extra:
        # Bring the lower drive into the spring sweep's local sector.
        for name, part in mounts.items():
            shared[f"lower {name}"] = part.translate((0, 0, -base.DROP))
        shared["lower lead"] = drive.lead(winch.NEUTRAL, base.DROP)
    for d in np.linspace(0, route.STROKE, 25):
        shifted = {n: base.raise_module(m) for n, m in slide(moving, d).items()}
        length = route.installed(d)
        envelope = base.radial(0, route.MID, route.SEAT, spring.outer / 2, length)
        envelope -= base.radial(
            0, route.MID, route.SEAT - 1, spring.outer / 2 - spring.wire, length + 2
        )
        flexible = {
            "spring OD": base.raise_module(envelope),
            "line": base.raise_module(cord(d)),
        }
        # Disjoint sectors also rule out moving-to-moving interference
        # for stations at different displacements.
        for name, part in {**shifted, **flexible}.items():
            x, y, _, _, ymax, _ = part.bounding_box()
            if max(abs(y), abs(ymax)) >= x / np.sqrt(3):
                raise ValueError(f"{name} leaves its station")
        try:
            check_pairs(combinations(flexible.items(), 2))
            check_pairs(product(shifted.items(), shared.items()))
            check_pairs(product(flexible.items(), {**shared, **shifted}.items()))
        except ValueError as e:
            raise ValueError(f"Travel {d:g} mm: {e}") from e
    return gap


def color(name):
    if name in ("foot", "backer", "back", "front", "STS3215"):
        return "#26394c"
    if name in ("tower", "saddle", "cradle", "second plate", "spacer tube"):
        return "#208984"
    if name in ("moving slider", "moving magnet"):
        return "#ed803b"
    if name.endswith("rim") or name == "drum":
        return "#eab452"
    if name == "carrier":
        return "#206454"
    if name in ("line", "lead", "wrap"):
        return "#f44950"
    if name == "spring":
        return "#77c1dc"
    if name == "beam":
        return "#c8d5df"
    return "#889ca8"


def scene(frame_parts, mounts, fixed, moving, spring, *, view):
    result = trimesh.Scene()

    def add(name, solid, angles):
        model = mesh(name, solid)
        model.visual = trimesh.visual.TextureVisuals(
            material=trimesh.visual.material.PBRMaterial(
                baseColorFactor=trimesh.visual.color.hex_to_rgba(color(name)),
                metallicFactor=0.35 if color(name) in ("#889ca8", "#c8d5df") else 0.04,
                roughnessFactor=0.56,
            )
        )
        for angle in angles:
            pose = trimesh.transformations.rotation_matrix(np.deg2rad(angle), [0, 0, 1])
            label = f"{angle} {name}"
            if label in result.geometry:
                raise ValueError(f"Duplicate assembly part {label}")
            result.add_geometry(
                model.copy(), node_name=label, geom_name=label, transform=pose
            )

    angles = base.ALL if view == "six" else base.STATIONS
    if view != "cutaway":
        for n, m in frame_parts.items():
            add(n, m, [0])
        for n, m in {**mounts, "wrap": wrap()}.items():
            add(n, m, base.STATIONS)
            if view == "six":
                add(n, m.translate((0, 0, -base.DROP)), base.ALL[1::2])
        add("lead", drive.lead(winch.NEUTRAL), base.STATIONS)
        if view == "six":
            add("lead", drive.lead(winch.NEUTRAL, base.DROP), base.ALL[1::2])
    if view != "bare":
        d = route.STROKE / 2
        parts = {
            **fixed,
            **slide(moving, d),
            "line": cord(d),
            "spring": coil(d, spring),
        }
        if view == "cutaway":
            del parts["back"]
        for n, m in parts.items():
            add(n, base.raise_module(m), [0] if view == "cutaway" else angles)
    # glTF uses metres and Y up. Keep the print files Z up in mm.
    result.apply_transform(
        trimesh.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0])
    )
    result.apply_scale(0.001)
    return result
