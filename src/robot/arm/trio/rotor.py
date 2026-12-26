"""The rotating elbow's functional surfaces, swept exclusions and load cases."""

from dataclasses import replace

import numpy as np
from manifold3d import Manifold as M

from robot.arm import bench

from . import links
from .layout import AXLE, TRAVEL, ZERO, L, P, box, pin


def offset_drive(d):
    return replace(d, standoff=P.rotor_standoff)


def domain(d):
    wheel = d.wheel()
    r = 2 * d.r
    # Keep the complete grooved band, anchor backing and paired seats.
    removable = pin(0, 0, -11, r - 5, 22) - pin(0, 0, -12, 14.5, 24)
    for s in (-1, 1):
        removable -= d.anchor(s).land().rotate((0, 0, -ZERO))
    ring = wheel - removable
    # Back each termination equally on both faces inside the track band.
    ring += ring.mirror((0, 0, 1)) ^ pin(0, 0, -11, r - 4.4, 22)
    core = pin(0, 0, -10, r - 4, 20) - pin(0, 0, -11, 13, 22)
    flat, barrel, bosses = links.socket_parts(d)
    skin = links.along(
        P.fore_seat - 4, 0, bench.BORE / 2 + 3.2, P.socket + 4
    ).translate((0, -d.fore_offset, 0))
    # End contact, sleeve and the washer pads. No cheek shape is prescribed.
    fixed = links.trim(d, skin + flat + bosses[0] + bosses[1] + links.fold_pad(d))
    socket = M.batch_hull([flat, barrel, *bosses])
    # Radial stock between the two swept fork tangents. Clear the
    # pinch screws and allow attachment down to the outside groove lip.
    side = pin(0, 0, P.rotor_lane, 86, 24 - P.rotor_lane, quality=180) - pin(
        0, 0, 6, 33, 20
    )
    keep = box(0, -77, 6, 220, 120, 20)
    side = (
        side
        ^ keep.rotate((0, 0, 180 - P.rotor_fold))
        ^ keep.rotate((0, 0, P.extension))
    )
    sides = side + side.mirror((0, 0, 1))
    outer = links.trim(d, socket + sides)
    for s in (-1, 1):
        tool = d.anchor(s).insertion().rotate((0, 0, -ZERO))
        outer -= tool + tool.mirror((0, 0, 1))
    return ring + fixed, core + outer


def blend_rim(d, field, origin, step):
    """Roll the branch roots onto both faces before restoring the exact tracks."""
    i, j, k = np.ogrid[tuple(slice(n) for n in field.shape)]
    x, y, z = origin[0] + step * i, origin[1] + step * j, np.abs(origin[2] + step * k)
    r = np.hypot(x, y)
    blend = P.rotor_blend

    def union(a, b):
        return np.maximum(a, b) + np.maximum(0, blend - np.abs(a - b)) ** 2 / (
            4 * blend
        )

    def inside(a, b):
        return -union(-a, -b)

    def sector(angle):
        a = np.deg2rad(angle)
        return x * np.sin(a) - y * np.cos(a) - 17

    # Start rounding inside the available clearance.
    # Otherwise clipping the smooth density surface recreates sharp walls.
    guard = inside(sector(P.extension), sector(180 - P.rotor_fold))
    guard = inside(guard, inside(r - 33, 86 - r))
    arms = inside(guard - blend * 0.65, inside(z - P.rotor_lane - 0.5, 23.5 - z))
    web = inside(P.rim_high - 0.45 - z, 2 * d.r + P.groove_wall - 0.45 - r)
    socket = inside(
        23.5 - np.hypot(y + d.fore_offset, z),
        inside(x - 27, P.fore_seat + P.socket + 2 - x),
    )
    cap = union(union(arms, web), socket)
    # A continuous backing behind the two washers carries the squeeze
    # into the sleeve without narrowing either half of the split.
    back = inside(
        inside(x - P.fore_seat, P.fore_seat + P.socket - x), -y - d.fore_offset - 10
    )
    seat = union(socket - 0.6, back)
    branch = union(inside(field, cap), seat)
    # Overlap the actual ring, keeping the smoothing operation away
    # from the protected outer groove faces.
    band = np.minimum(r - (2 * d.r - 4.5), 2 * d.r + 0.9 - r)
    rim = np.minimum(band, P.rim_high - 0.55 - z)
    return union(branch, rim)


def boundary(d, g):
    # Support both bearing bores over their actual widths.
    t = np.linspace(0, 2 * np.pi, 64, endpoint=False)
    fixed = np.zeros((len(g.xyz), 1), bool)
    for z in (-8, -5, 5, 8):
        points = np.column_stack(
            (AXLE.seat * np.cos(t), AXLE.seat * np.sin(t), np.full(len(t), z))
        )
        idx, w = g.patch(points, g.pitch * 0.6)
        fixed[idx[w > 0]] = True
    loads = {}

    def cable(q, sign):
        force = g.load()
        for s in (-1, 1):
            tension = P.pretension + s * sign * P.torque / (4 * d.r)
            turns = d.neutral_wrap + s * q
            a, z = d.path(s, 2, d.neutral_wrap - (np.arange(120) + 0.5) * turns / 120)
            a -= np.deg2rad(ZERO)
            n = np.column_stack((np.cos(a), np.sin(a), np.zeros_like(a)))
            points = n * (2 * d.r)
            points[:, 2] = z
            g.apply(force, points, -n * (tension * turns * 2 * np.pi / 120), g.pitch)
            anchor = d.anchor(s)
            angle = anchor.start - np.deg2rad(ZERO)
            normal = np.array([np.cos(angle), np.sin(angle), 0])
            knot = normal * 2 * d.r + [0, 0, anchor.height]
            g.apply(force, knot, s * tension * np.cross([0, 0, 1], normal), g.pitch)
        return force

    def lever(force, axis, value, reach):
        # Equivalent bearing forces at the two ends of the tube engagement.
        a, b = 6, P.socket - 6
        for x, mult in ((a, (b - reach) / (b - a)), (b, (reach - a) / (b - a))):
            vector = np.eye(3)[axis] * value * mult
            normal = vector / np.linalg.norm(vector)
            center = np.array([P.fore_seat + x, -d.fore_offset, 0])
            g.apply(force, center + normal * (bench.BORE / 2), vector, 6)

    for q in (-TRAVEL, 0, TRAVEL):
        for sign in (-1, 1):
            f = cable(q, sign)
            lever(f, 1, -sign * P.torque / (P.fore_seat + L), L)
            loads[f"drive {ZERO + 360 * q:g} {sign}"] = f
    for axis in (1, 2):
        for sign in (-1, 1):
            f = cable(0, 0)
            lever(f, axis, sign * P.gravity, L)
            loads[f"tip {axis} {sign}"] = f
    f = g.load()
    for x in links.STATIONS:
        for s in (-1, 1):
            g.apply(
                f,
                [P.fore_seat + x, -d.fore_offset - links.PINCH, 9 * s],
                [0, 0, -s * 100],
                6,
            )
    loads["clamp"] = f
    return fixed, loads


def neck(body):
    # The round envelope is already checked separately against the fork.
    return body - pin(0, 0, -10.001, 62, 20.002)


def worst(cases, metric, family=""):
    return max(case[metric] for key, case in cases.items() if key.startswith(family))


def qualify(row, reference):
    screen = row["print"]
    if (
        screen["isolated_core"] > 2
        or screen["trapped"] > 1
        or screen["inaccessible"] > 20
    ):
        return "Inspect thin connections or trapped support"
    for pitch, cases in row["meshes"].items():
        baseline = reference["meshes"][pitch]
        for family in ("drive", "tip", "clamp"):
            if worst(cases, "work", family) > P.work_ratio * worst(
                baseline, "work", family
            ):
                return f"{family} compliance at {pitch} mm"
        for metric in ("peak", "p95", "peel", "layer_shear", "deflection"):
            if worst(cases, metric) > 1.35 * worst(baseline, metric):
                return f"{metric} at {pitch} mm"
    return ""


def recipe():
    from pathlib import Path

    from robot.arm.fea.volume import Study

    from . import assembly, check, drive
    from .__main__ import build

    d = offset_drive(drive.select())
    parts = assembly.prints(d)
    study = Study(
        *domain(d),
        lambda g: boundary(d, g),
        P.young,
        P.poisson,
        P.rotor_targets,
        pitch=P.rotor_pitch,
        radius=P.rotor_filter,
        steps=P.rotor_steps,
        prune_cells=10,
        mirror_z=True,
        blend=lambda field, origin, step: blend_rim(d, field, origin, step),
        priorities=(("drive", P.rotor_drive_weight),),
    )

    def validate(part, row, reference):
        assembly.mesh(part)
        reject = qualify(row, reference)
        if reject:
            return reject
        row["access"] = check.check_tools(dict(parts, drum=part), d)
        row["sweep_samples"] = len(check.sweep(d, neck(part)))
        return ""

    def export(part, analysis):
        build(Path("build"), (part, analysis))

    return study, parts["drum"], P.rotor_meshes, validate, export


def report(analysis):
    yield "## Full 3D rotating elbow"
    yield ""
    yield "Loads include drive reversal, lateral and in-plane tip forces and clamp squeeze. See topology.json for per-case work, displacement and through-layer stress. Values below are family maxima. Selection uses both meshes."
    yield ""
    yield "| Design | cm³ | Mesh mm | Drive work N mm | Tip work N mm | Clamp work N mm | Max mm | P95 MPa | Peak MPa | Z tension MPa | Z shear MPa | Result |"
    yield "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|"
    for i, row in enumerate(analysis["records"]):
        label = f"{row['target']:.0%}" if i else "Reference"
        result = (
            "Selected"
            if i == analysis["selected"]
            else row.get("reject") or ("Pass" if i else "Baseline")
        )
        for h, cases in row.get("meshes", {}).items():
            values = [worst(cases, "work", key) for key in ("drive", "tip", "clamp")]
            values.extend(
                worst(cases, k)
                for k in ("deflection", "p95", "peak", "peel", "layer_shear")
            )
            yield (
                f"| {label} | {row['volume'] / 1000:.1f} | {h} | "
                + " | ".join(f"{v:.3f}" for v in values)
                + f" | {result} |"
            )
    screen = analysis["records"][analysis["selected"]]["print"]
    yield ""
    yield f"At {screen['pitch']} mm sampling, {screen['isolated_core']:.2f} mm³ isolated after {screen['radius']} mm erosion, {screen['trapped']:.2f} mm³ enclosed air and {screen['inaccessible']:.2f} mm³ isolated tool-center space. Inspect supports and thin sections in the slicer."
    yield ""
