"""The rotating elbow's functional surfaces, swept exclusions and load cases."""

from dataclasses import replace

import numpy as np

from robot.arm import bench

from . import envelope, fork, links, socket_field
from .anchor import KNOT
from .layout import AXLE, TRAVEL, ZERO, L, P, pin


def offset_drive(d):
    return replace(d, standoff=P.rotor_standoff)


def wheel_interfaces(d):
    # The routing is fitted to the finished web.
    return d.wheel(interfaces=True, blank=True)


def domain(d, sweep=None):
    fixed, socket = socket_field.regions(d)
    if sweep is None:
        sweep = envelope.Sweep(d, links.support())
    return wheel_interfaces(d) + fixed, stock(d, sweep, socket)


def stock(d, sweep, socket):
    r = 2 * d.r
    core = pin(0, 0, -10, r - 4, 20) - pin(0, 0, -11, 13, 22)
    side = sweep.stock()
    sides = side + side.mirror((0, 0, 1))
    outer = links.trim(d, socket + sides, release=True)
    return outer + core


def blend_rim(d, sweep, field, origin, step):
    """Roll the branch roots onto both faces before restoring the exact tracks."""
    i, j, k = np.ogrid[tuple(slice(n) for n in field.shape)]
    x, y, z = origin[0] + step * i, origin[1] + step * j, np.abs(origin[2] + step * k)
    r = np.hypot(x, y)

    def union(a, b, blend=P.rotor_blend):
        return np.maximum(a, b) + np.maximum(0, blend - np.abs(a - b)) ** 2 / (
            4 * blend
        )

    # Intersect free material with the actual available regions. Use
    # a common blend at the mandatory surfaces, without a prescribed web.
    clearance = sweep.clearance(x, y, z)
    sides = np.minimum(clearance - 0.6, z - P.rotor_lane - 0.6)
    center = np.minimum(P.rim_high - 0.5 - z, 2 * d.r - 4.5 - r)
    ceiling = P.rotor_half_width - 0.6 - z
    socket = ceiling
    for angle, cx, cy in socket_field.contacts(d):
        depth = (x - cx) * np.cos(angle) + (y - cy) * np.sin(angle)
        socket = np.minimum(socket, depth + 0.4)
    # Apply a single width limit across the socket and swept stock.
    # A step at either tangent plane would notch the branch above it.
    available = np.minimum(ceiling, union(center, union(sides, socket)))
    body = -union(-field, -available)
    body = union(body, socket_field.interfaces(d, x, y, z, union))
    rim = np.minimum(
        np.minimum(r - (2 * d.r - 4.5), 2 * d.r + 0.9 - r), P.rim_high - 0.55 - z
    )
    return union(body, rim)


def boundary(d, g, *, design=False, one_sided_nm=None, poses=None):
    """Default bench loads or a drive-only sweep with the return strand slack."""
    if one_sided_nm is not None and (design or not 0 < one_sided_nm < np.inf):
        raise ValueError("Use a positive elbow torque for analysis only")
    torque = P.torque if one_sided_nm is None else 1000 * one_sided_nm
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

    angle = np.deg2rad(ZERO)
    c, sn = np.cos(angle), np.sin(angle)
    rotation = np.array([[c, -sn, 0], [sn, c, 0], [0, 0, 1]])

    def cable(q, sign):
        force = g.load()
        for s in (-1, 1):
            if one_sided_nm is None:
                tension = P.pretension + s * sign * torque / (4 * d.r)
            elif s == sign:
                tension = torque / (2 * d.r)
            else:
                continue
            turns = d.neutral_wrap + s * q
            a, z = d.path(s, 2, d.neutral_wrap - (np.arange(120) + 0.5) * turns / 120)
            a -= np.deg2rad(ZERO)
            n = np.column_stack((np.cos(a), np.sin(a), np.zeros_like(a)))
            points = n * (2 * d.r)
            points[:, 2] = z
            g.apply(force, points, -n * (tension * turns * 2 * np.pi / 120), g.pitch)
            anchor = d.anchor(s)
            points, forces = anchor.loads(tension)
            g.apply(force, points @ rotation, forces @ rotation, g.pitch)
        return force

    def lever(force, axis, value, reach):
        # Equivalent bearing forces at the two ends of the tube engagement.
        a, b = 6, P.socket - 6
        for x, mult in ((a, (b - reach) / (b - a)), (b, (reach - a) / (b - a))):
            vector = np.eye(3)[axis] * value * mult
            normal = vector / np.linalg.norm(vector)
            center = np.array([P.fore_seat + x, -d.fore_offset, 0])
            g.apply(force, center + normal * (bench.BORE / 2), vector, 6)

    if poses is None:
        poses = (ZERO - 360 * TRAVEL, ZERO, ZERO + 360 * TRAVEL)
    for pose in poses:
        q = (pose - ZERO) / 360
        for sign in (-1, 1):
            f = cable(q, sign)
            lever(f, 1, -sign * torque / (P.fore_seat + L), L)
            loads[f"drive {pose:g} {sign}"] = f
    if one_sided_nm is not None:
        return fixed, loads
    for axis in (1, 2):
        for sign in (-1, 1):
            f = cable(0, 0)
            lever(f, axis, sign * P.gravity, L)
            loads[f"tip {axis} {sign}"] = f
    if design:
        # Independent unit reactions let the optimizer connect the two
        # required faces. Work is normalized per load during design.
        for i, (a, x, y) in enumerate(socket_field.contacts(d)):
            f = g.load()
            g.apply(f, [x, y, 0], [np.cos(a), np.sin(a), 0], g.pitch)
            loads[f"contact {i}"] = f
    return fixed, loads


def neck(body):
    # The round envelope is already checked separately against the fork.
    return body - pin(0, 0, -10.001, 62, 20.002)


def worst(cases, metric, family=""):
    return max(case[metric] for key, case in cases.items() if key.startswith(family))


def print_rejection(screen):
    if (
        screen["isolated_core"] > 2
        or screen["trapped"] > 1
        or screen["inaccessible"] > 20
    ):
        return "Inspect thin connections or trapped support"
    return ""


def qualify(row, reference):
    if reason := print_rejection(row["print"]):
        return reason
    for pitch, cases in row["meshes"].items():
        baseline = reference["meshes"][pitch]
        for family in ("drive", "tip"):
            if worst(cases, "work", family) > P.work_ratio * worst(
                baseline, "work", family
            ):
                return f"{family} compliance at {pitch} mm"
        for metric in (
            "peak",
            "p95",
            "peel",
            "layer_shear",
            "deflection",
            "alternating",
            "z_amplitude",
            "shear_amplitude",
        ):
            if worst(cases, metric) > 1.35 * worst(baseline, metric):
                return f"{metric} at {pitch} mm"
    return ""


def reversal_pairs():
    names = [f"drive {ZERO + 360 * q:g}" for q in (-TRAVEL, 0, TRAVEL)] + [
        "tip 1",
        "tip 2",
    ]
    return tuple((f"{name} -1", f"{name} 1") for name in names)


def operating_score(row, reference):
    # Study minimizes. Keep this identical to the stiffness plot.
    from .pareto import limiting_case

    pitch = min(row["meshes"], key=float)
    stiffness, _ = limiting_case(reference["meshes"][pitch], row["meshes"][pitch])
    return 100 / stiffness


def draw_space(d):
    # Reserve a path for tying each stopper in the design grid only.
    # Allow two design cells beyond the knot for density interpolation.
    radius, angle = replace(d, outlet_length=10).anchor(1).seat
    x = radius * np.cos(angle - np.deg2rad(ZERO))
    y = radius * np.sin(angle - np.deg2rad(ZERO))
    clearance = KNOT + 2 * P.rotor_pitch
    return pin(x, y, -30, clearance, 60) + pin(-x, -y, -30, clearance, 60)


def recipe(*, rebuild_fork=True):
    from pathlib import Path

    from robot.arm.fea.volume import Study

    from . import assembly, budget, check, drive
    from .__main__ import build

    d = offset_drive(drive.select())
    support, study_data = fork.solution(rebuild=rebuild_fork)
    sweep = envelope.Sweep(d, support)
    parts = assembly.prints(d, support)
    fixed, socket = socket_field.regions(d)
    ring = wheel_interfaces(d)

    def fit_print(study, part, row, layers, pitches, reference):
        fitted = replace(d, outlet_length=row["outlet_length"])
        actual = replace(study, boundary=lambda g: boundary(fitted, g))
        budget.fit_print(actual, part, row, layers, pitches, reference)

    study = Study(
        ring + fixed,
        stock(d, sweep, socket),
        lambda g: boundary(d, g),
        P.young,
        P.poisson,
        P.rotor_targets,
        pitch=P.rotor_pitch,
        radius=P.rotor_filter,
        steps=P.rotor_steps,
        sharpening=P.rotor_sharpen,
        fit_print=fit_print,
        fit_interfaces=d.fit_outlets,
        material=fork.profile(),
        design_material=replace(fork.profile(), infill=P.rotor_design_fill),
        prune_cells=10,
        member_radius=P.rotor_member_radius,
        mirror_z=True,
        reversals=reversal_pairs(),
        score=operating_score,
        restore=ring,
        refine_surface=True,
        design_void=draw_space(d),
        design_boundary=lambda g: boundary(d, g, design=True),
        blend=lambda field, origin, step: blend_rim(d, sweep, field, origin, step),
        priorities=(("drive", P.rotor_drive_weight),),
    )

    def validate(part, row, reference):
        if row["grams"] > P.rotor_mass_limit:
            return "Rotor exceeds mass limit"
        row["print_xyz_mm"] = assembly.orient("drum", part).extents.tolist()
        reject = qualify(row, reference)
        if reject:
            return reject
        fitted = replace(d, outlet_length=row["outlet_length"])
        row["access"] = check.check_tools(dict(parts, drum=part), fitted)
        row["sweep_samples"] = len(check.sweep(fitted, neck(part), support))
        return ""

    def export(part, analysis):
        analysis["fork"] = study_data
        build(Path("build"), (part, analysis), support)

    return study, parts["drum"], P.rotor_meshes, validate, export


def report(analysis):
    yield "## Full 3D rotating elbow"
    yield ""
    yield "Only operating loads enter the comparison. Each alternating stress is the maximum von Mises value of the elementwise half-difference of the two stress tensors. It screens reversal sensitivity. It cannot predict cycles to failure."
    yield ""
    profile = analysis["profile"]
    yield f"PETG screen with {profile['walls']} walls at {profile['width']:g} mm, {profile['skins']} top and bottom layers at {profile['height']:g} mm and {profile['infill']:.0%} gyroid. Estimated E in-plane {P.young:g} MPa, Z {P.young * profile['z_ratio']:g} MPa and transverse shear modulus {profile['shear_ratio']:.0%} of in-plane. Gyroid stiffness scales as fill fraction to power {profile['exponent']:g}. These are uncalibrated assumptions. Estimated mass at {profile['density']:g} g/cm³ excludes support."
    yield ""
    yield f"Rotor limit {P.rotor_mass_limit:g} g. The score is the largest compliance ratio relative to the reference web with the new eyes, six walls and 40% gyroid over all ten finer-grid cases. Lower is stiffer. Each row uses that geometry’s best passing print. The table below and topology.json give the wall and infill settings."
    yield ""
    yield "| Design · walls / fill | cm³ | g | Mesh mm | Drive mm | Tip mm | Drive alternating MPa | Tip alternating MPa | Peak MPa | Z tension MPa | Z shear MPa | Score | Result |"
    yield "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|"
    for i, row in enumerate(analysis["records"]):
        label = f"{row['target']:.0%}" if i else "Reference"
        settings = row.get("profile")
        if settings:
            label += f" · {settings['walls']} / {settings['infill']:.0%}"
        result = (
            "Selected"
            if i == analysis["selected"]
            else row.get("reject") or ("Pass" if i else "Baseline")
        )
        score = f"{row['score']:.3f}" if "score" in row else ("1.000" if not i else "—")
        if not row.get("meshes"):
            yield f"| {label} |" + " — |" * 11 + f" {result} |"
        for h, cases in row.get("meshes", {}).items():
            values = [
                worst(cases, k, family)
                for k in ("deflection", "alternating")
                for family in ("drive", "tip")
            ]
            values.extend(worst(cases, k) for k in ("peak", "peel", "layer_shear"))
            yield (
                f"| {label} | {row['volume'] / 1000:.1f} | {row['grams']:.1f} | {h} | "
                + " | ".join(f"{v:.3f}" for v in values)
                + f" | {score} | {result} |"
            )
    screen = analysis["records"][analysis["selected"]]["print"]
    yield ""
    yield f"At {screen['pitch']} mm sampling, {screen['isolated_core']:.2f} mm³ isolated after {screen['radius']} mm erosion, {screen['trapped']:.2f} mm³ enclosed air and {screen['inaccessible']:.2f} mm³ isolated tool-center space. Inspect supports and thin sections in the slicer."
    yield ""

    yield "### Projection history"
    yield ""
    yield "Fraction of editable cells between 0.1 and 0.9 before and after sharpening. Each step repeats the structural solve."
    yield ""
    yield f"During sharpening use a {P.rotor_member_radius:g} mm opening radius. The reconstructed fraction averages material in editable cells before exact CAD trimming. Remnants count smaller one-ended or detached pieces removed after a split in the last iteration."
    yield ""
    for target in P.rotor_targets:
        steps = [item for item in analysis["iterations"] if item["target"] == target]
        before = next(item for item in reversed(steps) if not item["beta"])
        last = steps[-1]
        yield f"- {target:.0%} target from {before['gray']:.1%} to {last['gray']:.1%}. Reconstructed fraction {last['built']:.1%}, removed remnants {last['severed']}."
    yield ""
    yield "### Mass-constrained settings on selected geometry"
    yield ""
    yield "Each row uses the finer mesh. The displacement is the largest nodal motion of the printed part under the indicated loading. Z and transverse shear amplitudes are the largest across all reversal pairs. Compare trends only. No filament or layer fatigue curve has been measured."
    yield ""
    yield "| Walls | Gyroid | g | Drive mm | Tip load mm | Drive alt MPa | Tip alt MPa | Z alt MPa | Shear alt MPa |"
    yield "|---:|---:|---:|---:|---:|---:|---:|---:|---:|"
    for trial in analysis["trials"]:
        cases = trial["cases"]
        values = [
            worst(cases, k, family)
            for k in ("deflection", "alternating")
            for family in ("drive", "tip")
        ]
        values.extend(worst(cases, k) for k in ("z_amplitude", "shear_amplitude"))
        yield (
            f"| {trial['walls']} | {trial['infill']:.0%} | {trial['grams']:.1f} | "
            + " | ".join(f"{v:.3f}" for v in values)
            + " |"
        )
    yield ""
