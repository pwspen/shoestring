"""Locked-joint comparison, cable margins and sampled installed clearance."""

import math
from itertools import combinations

import manifold3d as mf
import numpy as np
from scipy.spatial.transform import Rotation

from robot.arm import (
    balance,
    bowden,
    capstan,
    catalog,
    grasp,
    hubs,
    mesh,
    metrics,
    parts,
    platform,
    routing,
    spec,
    tripod,
    wide_wrist,
)
from robot.arm.bank.detail import strand
from robot.arm.split import (
    bank,
    layout,
    pulley,
    shaft,
    shoulder,
    takeoff,
    tension,
    wrist,
)


def frames(arm, hinges, lift=0, fold=0, pitch=0, side=0, roll=0, bank_angle=0):
    """SI closed pinch, degrees at the arm axes."""
    values = (
        dict.fromkeys(("thumb", "pair"), arm.ribbed.pinch)
        if arm.integrated
        else dict(zip(grasp.AXES, grasp.Drive(arm).pose(0, 0, 0), strict=True))
    )
    values["bank_roll"] = math.radians(bank_angle)
    values.update(
        zip(
            (
                "shoulder_lift",
                "elbow_flex",
                "wrist_flex",
                "wrist_deviation",
                "forearm_roll",
            ),
            np.radians([lift, fold, pitch, side, roll]),
            strict=True,
        )
    )
    result = {parts.WORLD: (np.zeros(3), Rotation.identity())}
    for h in hinges:
        at, r = result[h.parent]
        result[h.child] = (
            at + r.apply(h.at),
            r * Rotation.from_rotvec(values.get(h.name, 0) * np.array(h.axis)),
        )
    return result


def turret_metrics(arm):
    """Same local mass and parallel-axis shift as Newton, excluding links."""
    group = tripod.assembly(arm)[0]["turret"]
    mass, com, tensor = parts.mass_properties(group)
    inertia = tensor[2][2] + mass * (com[0] ** 2 + com[1] ** 2)
    # Include the spring OD in the rear envelope even though the solver
    # uses the lower eye as its inertia proxy.
    back = max(-mesh._solid(p).bounding_box()[0] for p in group)
    back = max(
        back,
        arm.balance.spring_back
        + max(arm.balance.lift.outer, arm.balance.crank.outer) / 2,
    )
    return len(group), sum(p.sheet is not None for p in group), mass, inertia, back


def measures(arm, lift=18, fold=18, pitch=0):
    bodies, hinges = tripod.assembly(arm)
    pose = frames(arm, hinges, lift, fold, pitch)
    distal = False
    total = np.zeros(3)
    moment = np.zeros((3, 3))
    inertia = np.zeros(3)
    origin = np.array([pose[k][0] for k in ("upper_arm", "elbow_hub", "forearm")])
    axes = np.array([[0, -1, 0], [0, 1, 0], pose["forearm"][1].apply(bank.X)])
    for h in hinges[1:]:
        distal |= h.child == "elbow_hub"
        roll = distal and h.child not in ("elbow_hub", "bank")
        n = 1 + int(distal) + int(roll)
        m, c, t = parts.mass_properties(bodies[h.child])
        at, r = pose[h.child]
        offset = at + r.apply(c) - origin[:n]
        local = r.inv().apply(axes[:n])
        total[:n] += m
        moment[:n] += offset * m
        inertia[:n] += (m * np.cross(axes[:n], offset) ** 2 + local * (local @ t)).sum(
            axis=1
        )
    at, r = pose["thumb"]
    lever = at + r.apply(grasp.tip(arm.fingers)) - origin
    # Two rows of load cases, empty and with 1 kg at the pinch.
    moments = np.stack([moment, moment + lever])
    hold = np.cross(axes, moments)[:, :, 2] * metrics.G
    assist = metrics.assistance(balance.slides(arm), lift, fold)
    # Include a zero pan moment for the shared drive transform.
    drives = metrics.drives(np.column_stack((np.zeros(2), hold)))[:, 1:3]
    return {
        "joint_hold": hold,
        "pinch": lever,
        "mass": total,
        "lift_hold": np.abs(drives[:, 0] - assist[1]),
        "elbow_hold": np.abs(drives[:, 1] - assist[2]),
        "inertia": inertia,
        "gravity": np.abs(hold[0]),
        "loaded": inertia + np.sum(np.cross(axes, lever) ** 2, axis=1),
        "roll_load": 9.81 * np.linalg.norm(np.cross(axes[2], moment[2] + lever[2])),
    }


def tie_loads(arm):
    """Simply supported shaft under simultaneous nominal return loads only."""
    box = arm.split.shoulder
    stock = catalog.load()
    left, right = shoulder.supports(arm, hubs.layout(arm))
    span = right - left
    inertia = math.pi / 64 * (box.shaft**4 - stock.bolts["m6"].clearance ** 4)
    young = arm.frame_study.young_6061
    x = np.linspace(0, span, 401)
    deflection = np.zeros_like(x)
    moment = np.zeros_like(x)
    total = 0.0
    reactions = np.zeros(2)
    for spring, _, high in balance.stock_ranges(arm):
        load = high.return_load / spring.count
        for lane in spring.lanes:
            a = lane - left
            b = span - a
            if min(a, b) <= arm.balance.beam_width / 2 + box.running:
                raise spec.SpecError("return pulley outside supports")
            total += load
            reactions += load * np.array([b, a]) / span
            near = x <= a
            deflection += np.where(
                near,
                load * b * x * (span**2 - b**2 - x**2),
                load * a * (span**2 - a**2 - (span - x) ** 2) * (span - x),
            ) / (6 * young * inertia * span)
            moment += np.where(near, load * b * x, load * a * (span - x)) / span
    # Isolated upper cantilever, fully fixed at nearest row. Apply the
    # entire larger support reaction transversely as a bending screen.
    depth, width, wall = box.upright
    section = (width * depth**3 - (width - 2 * wall) * (depth - 2 * wall) ** 3) / 12
    length = box.top - max(box.rows)
    force = max(reactions)
    lever = box.top - sum(box.rows) / 2
    # Same point load swept through all in-plane directions at either bolt
    # group. Bound direct shear plus the moment couple, ignoring friction.
    reach = max(abs(shoulder.axes(arm)[0][0] + box.mount_back), arm.balance.pulley / 2)
    bolt = force * (0.5 + math.hypot(lever, reach) / abs(box.rows[0] - box.rows[1]))
    bearing = bolt / (stock.bolts["m4"].diameter * stock.sheets[box.bridge].thickness)
    return {
        "Upper tie span between uprights (mm)": span * 1000,
        "Upper tie total return load (N)": total,
        "Upper tie deflection (mm)": deflection.max() * 1000,
        "Upper tie bending stress (MPa)": moment.max() * box.shaft / 2 / inertia / 1e6,
        "Peak upright reaction from returns (N)": force,
        "Upright tip flex under transverse reaction (mm)": 1000
        * force
        * length**3
        / (3 * young * section),
        "Upright gross bending stress (MPa)": force
        * length
        * depth
        / (2 * section)
        / 1e6,
        "Bridge bolt load bound from returns (N)": bolt,
        "Bridge bearing from returns (MPa)": bearing / 1e6,
    }


def loads(arm):
    s = arm.split
    c = arm.capstan
    route = list(capstan.routes(arm))[1]
    fillet = math.asin((c.cord + c.anchor) / (c.drum - c.cord / 2 - c.anchor))
    remaining = (
        (route.sector - math.radians(np.ptp(s.range))) / 2
        + math.radians(s.stagger)
        - fillet
        - c.stroke / c.screw_radius
    )
    roll = arm.joints[arm.index["forearm_roll"]]
    rated, limit = parts.torque_limits(arm, roll)
    reserve, half = layout.winding(arm)
    ref = s.counterweight
    follower = balance.slides(arm)[1]
    angles = np.linspace(arm.drive.crank_min, arm.joints[1].range[1] - s.range[0], 1001)
    peak = max(abs(follower.pull(math.radians(angle)).torque) for angle in angles)
    half_delta = peak / (2 * ref.radius)
    return {
        "Reference wrap at worst end (deg)": takeoff.reserve(arm),
        "Reference slack side at nominal peak (N)": ref.preload - half_delta,
        "Reference tight side at nominal peak (N)": ref.preload + half_delta,
        "Outlet remaining after fillet and full adjustment (deg)": math.degrees(
            remaining
        ),
        "Elbow helix edge margin (mm)": 1000 * route.edge_margin,
        "Roll rated output (Nm)": rated,
        "Roll peak command (Nm)": limit,
        "Roll slack side at limit (N)": arm.compact.pretension - half,
        "Roll tight side at limit (N)": arm.compact.pretension + half,
        "Pinion wrap remaining at limit (deg)": reserve,
        "Peak estimated pinion line load (N/mm)": (arm.compact.pretension + half)
        / (1000 * s.pinion),
    }


def routes(arm, steps=20):
    """Test tension disk, wheel travel, stroke and housing curvature."""
    t, w = arm.tripod, arm.wide_wrist
    drive = grasp.Drive(arm)
    floor, capacity_n = tripod.limits(arm)
    max_wrap = np.zeros(len(grasp.PORTS))
    samples = []
    spans = shaft.Spans(arm)
    joint = arm.joints[arm.index["forearm_roll"]]
    rolls = np.radians(np.linspace(*joint.range, 77))
    payout, arms = np.stack([spans.at(q) for q in rolls]).transpose(1, 0, 2)
    reactions = []
    for p, d in wide_wrist.poses(w, steps):
        path = tripod.route(arm, p, d)
        _, capacity, bias = wide_wrist.capacity(arm, path)
        loop = bowden.loop(arm, p, d, jointed=True)
        max_wrap = np.maximum(max_wrap, loop.wrap)
        # Free hand against its springs. Use the high-tension side of each guide.
        wrist_load = arms[:, :3] @ (bias * wide_wrist.friction(arm, path))
        reactions.append(
            [
                max(
                    abs(
                        wrist_load
                        + arms[:, 3:]
                        @ (drive.bias(travel) * np.exp(t.friction * loop.wrap))
                    )
                )
                for travel in (drive.pinch, drive.stroke)
            ]
        )
        samples.append(
            [
                capacity,
                pulley.margin(arm, path),
                min(loop.bends),
                min(bias),
                max(bias),
                max(path.wrap + path.turn),
                *path.length,
            ]
        )
    r = np.array(samples)
    # Compare like ports in hand order. Friction reverses on release.
    friction = np.exp(t.friction * max_wrap)
    rated = capacity_n[1::2][tripod.FINGER_ORDER]
    release = drive.bias(np.zeros(3)) / friction
    pinch = drive.bias(drive.pinch) * friction
    fist = drive.bias(drive.stroke) * friction
    rated_roll, peak = parts.torque_limits(arm, joint)
    grip, fist_roll = np.max(reactions, axis=0)
    excursion = np.ptp(payout, axis=0)
    return {
        "Shaft twist at limit (deg)": math.degrees(peak / shaft.stiffness(arm)),
        "Max extra payout (mm)": payout.max() * 1000,
        "Roll reaction at 10 N per line (Nm)": max(abs(arms.sum(axis=1))) * 10,
        "Worst free pinch roll reaction (Nm)": grip,
        "Rated roll left before gravity at free pinch (Nm)": rated_roll - grip,
        "Worst free fist roll reaction (Nm)": fist_roll,
        "Wrist poses": len(r),
        "Finger release above target tension floor (N)": min(release) - floor,
        "Pinch continuous margin, free hand (N)": min(rated - pinch),
        "Full fist continuous margin, free hand (N)": min(rated - fist),
        "Full fist pair tension (N)": fist[grasp.PORTS.index("pair")],
        "Finger travel remaining including sensor reserve and seating (mm)": 1000
        * (
            arm.bank.pull
            - max(drive.stroke + excursion[3:])
            - arm.split.takeup_reserve
            - arm.fingers.seat
        ),
        "Minimum torque disk (Nm)": min(r[:, 0]),
        "Minimum wheel travel margin (mm)": 1000 * min(r[:, 1]),
        "Minimum housing bend (mm)": 1000 * min(r[:, 2]),
        "Lowest bias (N)": min(r[:, 3]),
        "Highest bias (N)": max(r[:, 4]),
        "Worst wrist bend (deg)": math.degrees(max(r[:, 5])),
        "Travel left including sensor reserve (mm)": 1000
        * (
            arm.bank.pull
            - max(np.ptp(r[:, 6:], axis=0) + excursion[:3])
            - arm.split.takeup_reserve
        ),
    }


def shapes(solids):
    return [(p.name, mesh._solid(p)) for p in solids if p.name != "hardware"]


def transform(group, frame):
    point, rotation = frame
    mat = np.column_stack((rotation.as_matrix(), point))
    return [(k, m.transform(mat)) for k, m in group]


def gap(left, right, cap=0.005):
    """Mesh distance in metres, capped. Broad phase before expensive mesh tests."""
    a, b = (
        np.array([obj.bounding_box() for _, obj in group]) for group in (left, right)
    )
    mask = np.maximum(a[:, None, :3] - b[None, :, 3:], b[None, :, :3] - a[:, None, 3:])
    result = (cap, "", "")
    for i, j in zip(*np.where((mask < cap).all(axis=2)), strict=True):
        name, x = left[i]
        other, y = right[j]
        result = min(result, (x.min_gap(y, cap), name, other))
    return result


def service_parts(group):
    return [
        p
        for p in group
        if p[0].startswith("service_") and p[0] not in ("service_lock", "service_nut")
    ]


def service_gaps(arm, solids, hinges):
    """Full axial sweep of each sleeve with both joints held at zero."""
    result = {}
    pose = frames(arm, hinges)
    for lift, body, joint in (
        (True, "turret", "upper_arm"),
        (False, "upper_arm", "elbow_hub"),
    ):
        label = "Lift" if lift else "Elbow"
        installed = solids[body]
        moving = transform(solids[joint], pose[joint])
        near = [p for p in installed if not p[0].startswith("service_")]
        for name, shape in service_parts(installed):
            # Bond faces intentionally touch the tube or turret cheek.
            contact = (
                ("side+" if lift else "tube")
                if name.endswith(("mount", "guide"))
                else None
            )
            key = label + " service drive to surroundings"
            result[key] = min(
                result.get(key, (math.inf, "", "")),
                gap([(name, shape)], [p for p in near if p[0] != contact]),
            )
        route = next(r for r in capstan.routes(arm) if r.name == label.lower())
        runs = [
            (
                route.name,
                strand(capstan.strand(arm, route, sign, f), arm.capstan.cord / 2),
            )
            for sign in (-1, 1)
            for f in (0, 1)
        ]
        result[label + " service drive to helix extremes"] = gap(
            service_parts(installed), runs
        )
        if not lift:
            t = arm.split.tension
            tool = shapes(
                p for p in tension.drive(arm, False) if p.name in tension.REMOVABLE
            )
            # Raise the tool from below the drum, then slide into the motor socket.
            # The socket bore and open guide are intentional fits.
            shift = (t.socket + t.fit) * bank.X
            drop = (arm.capstan.drum + arm.capstan.guide_lip) * bank.Z
            path = []
            for name, obj in tool:
                raised = obj.translate(shift)
                path.append(
                    (name, mf.Manifold.batch_hull([raised, raised.translate(-drop)]))
                )
                path.append((name, mf.Manifold.batch_hull([raised, obj])))
            obstacles = transform(near + runs, pose[body]) + moving
            result["Elbow tool insertion at zero fold"] = gap(
                transform(path, pose[body]), obstacles
            )
        sleeves = [
            p
            for engaged in (False, True)
            for p in tension.drive(arm, lift, engaged)
            if p.name == "service_sleeve"
        ]
        lo, hi = sorted(p.at[0] for p in sleeves)
        part = sleeves[0]
        sweep = (
            mf.Manifold.cylinder(
                hi - lo + part.size[2],
                part.size[0],
                part.size[0],
                mesh.SEGMENTS,
                center=True,
            )
            .rotate((0, 90, 0))
            .translate(((lo + hi) / 2, *part.at[1:]))
        )
        obstacles = transform(
            [p for p in installed if p[0] not in ("service_sleeve", "service_shaft")],
            pose[body],
        )
        result[label + " sleeve during engagement"] = gap(
            transform([("sleeve", sweep)], pose[body]),
            obstacles + [p for p in moving if p[0] != "tension_screw"],
        )
    return result


def shoulder_gaps(arm, bodies, hinges, upper_mesh, turret_pose, turret):
    """Include the occupied coil volume even where the live mesh shows a hook."""
    gaps = {}

    def update(name, result):
        gaps[name] = min(gaps.get(name, result), result)

    # Screen the largest possible hook-to-hook coil envelopes at every
    # lift pose. The current Newton model carries their mass at the lugs.
    s = arm.split
    groups = []
    box = arm.split.shoulder
    for spring, _, high in balance.stock_ranges(arm):
        envelopes = [
            parts.Solid(
                f"{spring.part} at {lane * 1000:g} mm",
                "cylinder",
                (spring.outer / 2, high.length, 0),
                (
                    -box.back,
                    lane,
                    arm.arm.shoulder_height + box.bottom + box.eye + high.length / 2,
                ),
                "z",
                "steel",
                1,
            )
            for lane in spring.lanes
        ]
        groups.append(transform(shapes(envelopes), turret_pose))
    coils = [c for group in groups for c in group]
    update("Spring to spring", gap(groups[0], groups[1]))
    for group in groups:
        for first, second in combinations(group, 2):
            update("Paired coils", gap([first], [second]))
    update(
        "Spring envelopes to ribs and pulleys",
        gap(
            coils, [p for p in turret if p[0].endswith(("_rib", "_return", "_pulley"))]
        ),
    )
    frame = [p for p in turret if p[0].startswith(("upright", "bridge_"))]
    update("Spring envelopes to uprights and brackets", gap(coils, frame))
    # The entire balance line stays in one Y plane, including both wraps.
    # Bound every angle against the new hardware in the turret's local frame.
    for name, solid in shapes(bodies["turret"]):
        if name.startswith(("upright", "bridge_")) or name in ("side+", "side-"):
            _, start, _, _, stop, _ = solid.bounding_box()
            for spring in (arm.balance.lift, arm.balance.crank):
                for lane in spring.lanes:
                    update(
                        "Balance lines to side hardware, axial bound",
                        (
                            max(start - lane, lane - stop) - arm.balance.cable_radius,
                            f"line at {lane * 1000:g} mm",
                            name,
                        ),
                    )

    update(
        "Spring envelopes to cheeks",
        gap(coils, [p for p in turret if p[0] in ("side+", "side-")]),
    )
    posts = frame + [
        p
        for p in turret
        if p[0].endswith(("_rib", "_axle", "_pulley", "_return", "_lug"))
    ]
    lift, elbow = balance.slides(arm)
    for angle in np.arange(arm.joints[1].range[0], arm.joints[1].range[1] + 1):
        origin, rotation = frames(arm, hinges, angle)["upper_arm"]
        upper = transform(upper_mesh, (origin, rotation))
        update("Parked lift drive to upper arm", gap(service_parts(turret), upper))
        update("Parked elbow drive to turret", gap(service_parts(upper), turret))
        update("Upper arm to fixed balance hardware", gap(upper, posts))
        update(
            "Elbow lines to cross shafts",
            gap(
                [p for p in upper if p[0].startswith("elbow_strand")],
                [p for p in posts if p[0] in ("return_axle", "anchor_axle")],
            ),
        )
        update("Upper arm to springs", gap(upper, coils))
        update(
            "Reference drive to turret",
            gap([p for p in upper if p[0].startswith("reference_")], turret),
        )
        p = lift.pull(math.radians(angle))
        b = arm.balance
        for lane in b.lift.lanes:
            line = strand(
                [
                    [p.x, lane, p.z],
                    [
                        b.pulley * (math.cos(p.tangent) - 1),
                        lane,
                        lift.height + b.pulley * math.sin(p.tangent),
                    ],
                ],
                b.cable_radius,
            )
            update(
                "Lift line to upper arm outside eye",
                gap(upper, [("lift cable", line.translate(origin))]),
            )
    # At the spacer lane the incoming elbow cable is closest to the axis
    # at the low stop. Bound all spacer clockings by their swept radius.
    spacer = next(p for p in bodies["upper_arm"] if p.name == "drive_spacer0")
    radius = math.hypot(spacer.at[0], spacer.at[2]) + spacer.size[0]
    for angle in np.arange(
        arm.drive.crank_min, arm.joints[1].range[1] - s.range[0] + 1
    ):
        update(
            "Elbow line to lift spacer sweep",
            (
                layout.cable_gap(
                    elbow, math.radians(angle), radius, arm.balance.cable_radius
                ),
                "elbow cable",
                "spacers",
            ),
        )
    return gaps, coils


def swept_bank(envelope):
    """Circumscribed cylinders cover every clocking except the tapered strike.
    Its outer surface is already a surface of revolution.
    """

    def sections():
        # The keeper towers start well forward of the narrow rear bearing cup.
        for name, obj in envelope:
            if name == "bank_carrier":
                lo, _, _, hi, _, _ = obj.bounding_box()
                for x in np.linspace(lo, hi, 41)[1:9]:
                    obj, rear = obj.split_by_plane(bank.X, x)
                    yield name, rear
            yield name, obj

    bounds = set()
    for name, obj in sections():
        if name == "closed_strike":
            yield name, obj
            continue
        lo, _, _, hi, _, _ = obj.bounding_box()
        vertices = obj.to_mesh().vert_properties
        radius = np.linalg.norm(vertices[:, 1:3], axis=1).max()
        # Group matching stations, rounding outwards to microns.
        key = (math.floor(lo * 1e6), math.ceil(hi * 1e6), math.ceil(radius * 1e6))
        if key in bounds:
            continue
        bounds.add(key)
        left, right, r = np.array(key) * 1e-6
        r /= math.cos(math.pi / 96)
        yield (
            name,
            mf.Manifold.cylinder(right - left, r, r, 96)
            .rotate((0, 90, 0))
            .translate((left, 0, 0)),
        )


def clearance(arm):
    s = arm.split
    bodies, hinges = tripod.assembly(arm)
    solids = {k: shapes(v) for k, v in bodies.items()}
    neutral = frames(arm, hinges, s.lift)
    fixed = transform(solids["upper_arm"], neutral["upper_arm"])
    # Circumscribe the rectangular rails at every pan angle, including
    # the sector below the mounting datum reached by the folded hand.
    t = hubs.layout(arm).t
    r = platform.radius(arm) / math.cos(math.pi / mesh.SEGMENTS)
    base = mf.Manifold.cylinder(arm.frame.pan_rise + t, r, r, mesh.SEGMENTS).translate(
        (0, 0, -t)
    )
    turret = transform(solids["turret"], neutral["turret"]) + [("pan platform", base)]

    # Separate the fixed tube subassembly for local clearance tests.
    def on_tube(name):
        return name == "tube"

    fork = [p for p in solids["elbow_hub"] if not on_tube(p[0])]
    static = [
        (k, m.translate(-s.height * bank.Z))
        for k, m in solids["elbow_hub"]
        if on_tube(k)
    ]
    # The wrist is indexed near closure. The bank can rotate independently.
    envelope = solids["bank"]
    swept = list(swept_bank(envelope))
    fore = solids["forearm"] + static + envelope
    distal = [h.child for h in hinges[4:] if h.child != "bank"]
    gaps = {}

    def update(name, result):
        gaps[name] = min(gaps.get(name, result), result)

    carrier = [p for p in envelope if p[0] == "bank_carrier"]
    tube = [p for p in fore if p[0] == "tube"]
    reference = [p for p in fixed if p[0].startswith("reference_")]
    carriers = [
        p for p in fixed if p[0].startswith(("drum_", "rail_spacer", "rail_tie"))
    ]
    heads = [p for p in fork if p[0].startswith("drum_") and p[0].endswith("_head")]
    fixed_ears = [p for p in fixed if p[0].startswith(("elbow_ear", "elbow_hardware"))]
    shoulder_clearances, coils = shoulder_gaps(
        arm, bodies, hinges, solids["upper_arm"], neutral["turret"], turret
    )
    gaps.update(shoulder_clearances)
    gaps.update(service_gaps(arm, solids, hinges))
    stations = [
        [p for p in envelope if p[0].startswith(f"bank{i + 1}_")]
        for i in range(arm.bank.count)
    ]
    for group in stations:
        update(
            "Case to fixed cradle",
            gap([p for p in group if p[0].endswith("_STS3215")], carrier),
        )
        update(
            "Winder to carrier",
            gap([p for p in group if p[0].endswith("_winder")], carrier),
        )
        update(
            "Sensor space to tube",
            gap([p for p in group if p[0].endswith("_sensor_space")], tube),
        )
    for first, second in combinations(stations, 2):
        update("Adjacent fixed stations including sensor space", gap(first, second))
    update(
        "Bank to both loops over fold, full-roll bound",
        (bank_cord_gap(arm, envelope), "bank", "straight cords"),
    )
    drum = [
        p for p in fork if p[0].startswith(("split_drum", "drum_guide", "termination"))
    ]
    drive = [
        p
        for p in fore
        if p[0].startswith(("socket_flange", "socket_cage", "socket_lid"))
    ]
    mounted = transform(swept, (s.height * bank.Z, Rotation.identity()))
    update(
        "Sensor space to bearing cup",
        gap(
            [p for p in envelope if p[0].endswith("_sensor_space")],
            [p for p in envelope if p[0] == "carrier_extension"],
        ),
    )
    update(
        "Bank to fork",
        gap(mounted, [p for p in fork if p[0].startswith("fork_")]),
    )
    update("Bank to elbow drum", gap(mounted, drum, 0.010))
    for roll in np.linspace(*arm.joints[3].range, 39):
        frame = (s.height * bank.Z, Rotation.from_euler("x", roll, degrees=True))
        update(
            "Roll spring pack to fork and pinion", gap(transform(drive, frame), fork)
        )
    winch = [
        (k, m.translate(bank.Z * arm.compact.travel))
        for k, m in fork
        if k == "fork_roll_winch"
    ]
    update(
        "Spring flange to winch at tight slot end",
        gap(
            transform(
                [p for p in drive if p[0] == "socket_flange"],
                (s.height * bank.Z, Rotation.identity()),
            ),
            winch,
        ),
    )
    update(
        "Wrist nose to fixed tube",
        gap([p for p in fore if p[0].startswith("nose_")], tube),
    )
    update(
        "Axial wrist nose to outer bearing seat",
        gap(
            [(k, m.translate(s.height * bank.Z)) for k, m in fore if k == "nose_hub"],
            [p for p in fork if p[0] == "outer_seat"],
        ),
    )
    update(
        "Thrust collar to fixed tube",
        gap([p for p in fore if p[0] == "socket_thrust"], tube),
    )
    upper_clear = [item for item in fixed if not item[0].startswith("closed_")]
    new_fork = [
        item for item in fork if item[0].startswith(("fork_roll_", "fork_core"))
    ]
    ears = [p for p in fork if p[0] in ("fork_fork+", "fork_fork-")]
    clamp = [p for p in fixed if p[0].startswith("elbow_hardware")]
    saddle = [item for item in fixed if item[0].startswith("closed_")]
    angles = np.arange(math.ceil(s.range[0]), s.range[1])
    for angle in np.unique(np.r_[s.range, angles, s.command]):
        _, guide = layout.guide(arm, s.lift, angle)
        pose = frames(arm, hinges, s.lift, angle, s.pitch * guide)
        moving = transform(solids["forearm"] + static, pose["forearm"]) + transform(
            swept, pose["bank"]
        )
        hand = [p for k in distal for p in transform(solids[k], pose[k])]
        if s.command[0] <= angle <= s.command[1]:
            assembly = moving + transform(fork, pose["elbow_hub"])
            update("Command range to closed saddle", gap(assembly, saddle))
        update(
            "Fork plates to upper clamp", gap(transform(ears, pose["elbow_hub"]), clamp)
        )
        update(
            "Fork screw heads to fixed ears",
            gap(transform(heads, pose["elbow_hub"]), fixed_ears),
        )
        update(
            "Rotating fork and drums to fixed brackets",
            gap(
                transform(
                    [
                        p
                        for p in fork
                        if not p[0].startswith(
                            ("drum_hub", "journal_pack", "fork_land")
                        )
                    ],
                    pose["elbow_hub"],
                ),
                carriers,
            ),
        )
        update(
            "Parked elbow drive to fork and drum",
            gap(service_parts(fixed), transform(fork, pose["elbow_hub"])),
        )
        update("Forearm to upper arm", gap(moving, upper_clear))
        update("Reference loop to forearm", gap(moving, reference))
        update(
            "Reference loop to fork",
            gap(
                transform(
                    [p for p in fork if not p[0].startswith("reference_")],
                    pose["elbow_hub"],
                ),
                reference,
            ),
        )
        update(
            "Roll drive and core to upper arm",
            gap(transform(new_fork, pose["elbow_hub"]), upper_clear),
        )
        update("Folding hand to upper arm", gap(hand, fixed))
        update("Hand and forearm to turret", gap(hand + moving, turret + coils))
        for k, m in hand:
            update("Hand above mounting plane", (m.bounding_box()[2], k, "ground"))
    # Only the hand's path past the turret depends on lift. Sweep the
    # guided fold over the screened band at every degree. The arm may
    # reach under its mounting plane there, so report that height signed.
    low, high = s.guided_lifts
    lowest = (math.inf, "", "")
    for lift in np.unique(np.r_[low, np.arange(math.ceil(low), high), high]):
        cap = min(s.range[1], lift - arm.drive.crank_min)
        for angle in np.unique(np.r_[np.arange(s.guide[0], cap), cap]):
            fold, weight = layout.guide(arm, lift, angle)
            pose = frames(arm, hinges, lift, fold, s.pitch * weight)
            hand = [p for k in distal for p in transform(solids[k], pose[k])]
            update(
                "Guided hand and forearm to turret over the lift band",
                gap(
                    hand
                    + transform(solids["forearm"] + static, pose["forearm"])
                    + transform(swept, pose["bank"]),
                    turret + coils,
                ),
            )
            for k, m in hand:
                lowest = min(lowest, (m.bounding_box()[2], k, f"{lift:g}° lift"))
    gaps["Lowest guided hand over the lift band, signed height"] = lowest
    bars = [
        p
        for p in fore
        if p[0].startswith(
            (
                "wrist_axle",
                "wrist_stop",
                "wrist_wheel",
                "wrist_bracket",
                "wrist_guide_plate",
                "wrist_flare",
            )
        )
    ]
    for p, d in wide_wrist.poses(arm.wide_wrist, 20):
        pose = frames(arm, hinges, pitch=math.degrees(p), side=math.degrees(d))
        point, r = pose["forearm"]
        hand = []
        for k in distal:
            x, q = pose[k]
            hand.extend(transform(solids[k], (r.inv().apply(x - point), r.inv() * q)))
        shift = pulley.translations(arm, p, d)

        def slide(group, shift=shift):
            return [(k, m.translate(shift[k]) if k in shift else m) for k, m in group]

        update("Wrist guides to moving hand", gap(slide(bars), hand))
        loops = bowden.loop(arm, p, d, jointed=True).paths(49)
        obstacles = [
            obj
            for obj in (slide(fore) + hand)
            if obj[0].startswith(("anchor", "wrist_", "ferrule", "mount", "power"))
        ]
        for i, path in enumerate([*routing.wrist_lines(arm, p, d), *loops]):
            radius = arm.tendon.line / 2 if i < 3 else arm.tripod.housing_od / 2
            obj = strand(unique(path) + bank.X * arm.links["forearm"].length, radius)
            ignore = (
                f"wrist_wheel{i}",
                f"wrist_flare{i}",
                f"wrist_socket{i - 3}",
                f"ferrule_seat{i - 3}",
                "wrist_cartridge",
            )
            update(
                "Moving cables to wrist hardware outside seats",
                gap(
                    [(str(i + 1), obj)],
                    [item for item in obstacles if item[0] not in ignore],
                ),
            )
    leads = shapes([part for _, part in wrist.cords(arm)])
    stop = [p for p in fore if p[0] in ("strike_collar", "closed_strike")]
    update("Neutral tendon to closed stop", gap(leads, stop))
    update(
        "Closed stop to wrist", gap(stop, [p for p in fore if p[0].startswith("wrist")])
    )
    update("Neutral tendon to carrier", gap(leads, carrier, 0.010))
    for name, m in leads:
        if name.endswith("_2") and int(name.split("_")[1]) >= 3:
            update(
                "Exposed leads to tube and cap",
                gap(
                    [(name, m)],
                    [
                        item
                        for item in fore
                        if not item[0].startswith(
                            ("bank", "wrist_flare", "ferrule_seat")
                        )
                    ],
                ),
            )
    update(
        "Neutral tendon to roll fork",
        gap(transform(leads, (s.height * bank.Z, Rotation.identity())), fork),
    )
    gaps.update(roll_gaps(arm, static + envelope, solids["forearm"]))
    return gaps


def roll_gaps(arm, static, rotor, count=77):
    """Test wrist eyes relative to carrier exits in the rotating bank frame."""
    results = {}

    def update(key, value):
        results[key] = min(results.get(key, value), value)

    paths = list(wrist.leads(arm))
    tip = [p for p in rotor if p[0].startswith(("wrist", "ferrule", "nose"))]
    tube = [p for p in static if p[0] == "tube"]
    strike = [p for p in static if p[0] in ("closed_strike", "carrier_extension")]
    for roll in np.linspace(*arm.joints[arm.index["forearm_roll"]].range, count):
        r = Rotation.from_euler("x", roll, degrees=True)
        moving = transform(tip, (np.zeros(3), r))
        lines = []
        for i, path in enumerate(paths):
            segment = np.stack((path[2], r.apply(path[3])))
            line = (str(bank.FEED_ORDER[i] + 1), strand(segment, arm.tendon.line / 2))
            ignore = (f"wrist_flare{i}", f"ferrule_seat{i - 3}")
            update(
                "Rolling spans to wrist outside eyes",
                gap([line], [p for p in moving if p[0] not in ignore]),
            )
            if lines:
                update("Rolling span to span", gap([line], lines))
            lines.append(line)
        update("Rolling spans to tube", gap(lines, tube))
        update("Rolling spans to closed stop", gap(lines, strike))
    return results


def packing(arm):
    """Case bounds excluding ears and plugs, plus provisional sensor mass."""
    s = arm.split
    length, width, depth = catalog.load().motors["sts3215"].body
    return {
        "Minimum case inner radius, radial shaft (mm)": 1000
        * layout.case_limit(arm, width),
        "Minimum case inner radius, tangential shaft (mm)": 1000
        * layout.case_limit(arm, depth),
        "Minimum case inner radius, length across tube (mm)": 1000
        * layout.case_limit(arm, length),
        "Servo centre radius (mm)": 1000 * (s.case_inner + depth / 2),
        "Case to tube (mm)": 1000 * (s.case_inner - arm.tube.outer / 2),
        "Sensor reserve per line (g)": 1000 * s.sensor_mass,
    }


def tracking(arm):
    """Check entry angle, single-layer width and fixed guide locations."""
    s = arm.split
    angle = 0
    width = clearance = math.inf
    _, across, height = s.sensor_box
    y, z = s.sensor_centre
    for (i, exit_point), line in zip(
        wrist.sensor_entries(arm), wrist.feeds(arm), strict=True
    ):
        n, t = bank.axes(arm, i)
        turns = arm.bank.pull / (math.pi * arm.bank.pitches[i])
        walk = turns * arm.capstan.pitch
        width = min(width, s.winder_width - 2 * s.lip - arm.tendon.line - walk)
        # The outlet stays fixed while the tangent walks along the spindle.
        # Both ends of each limiting chord bound the intermediate paths.
        for sign in (-1, 1):
            start = line[0] + arm.links["forearm"].length * bank.X + sign * walk / 2 * n
            span = exit_point - start
            angle = max(
                angle, math.degrees(math.atan2(np.linalg.norm(span[1:]), span[0]))
            )
        clearance = min(
            clearance,
            across / 2 - abs(exit_point @ t - y),
            height / 2 - abs(exit_point @ n - z),
            height / 2 - abs(s.exit_land - z),
        )
    return {
        "Max drum departure from axial incl walk (deg)": angle,
        "Turns to use full specified pull on smallest winder": arm.bank.pull
        / (math.pi * min(arm.bank.pitches)),
        "Single layer winder width remaining (mm)": width * 1000,
        "Line to sensor envelope edge incl walk (mm)": (clearance - arm.tendon.line / 2)
        * 1000,
        "Reserved line take-up (mm)": 1000 * s.takeup_reserve,
    }


def closed_impact(arm, inertia, speed=3):
    stroke = arm.stops.pad * arm.stops.compression
    energy = inertia * speed**2 / 2
    torque = parts.torque_limits(arm, arm.joints[2])[1]
    radius, length, width = arm.split.closed_face
    turn = math.asin(stroke / radius)
    force = (energy + torque * turn) / stroke
    area = (length - 2 * arm.split.backing) * width
    return math.degrees(turn), energy, force, force / area / 1e6


def unique(path):
    return path[np.r_[True, np.linalg.norm(np.diff(path, axis=0), axis=1) > 1e-9]]


def cable_gaps(arm, steps=20):
    """Minimum separation of routed sleeve and cord meshes through tilt."""
    t = arm.tripod
    minimum = 0.005
    offending = ()
    for p, d in wide_wrist.poses(arm.wide_wrist, steps):
        arcs = routing.wrist_lines(arm, p, d)
        housings = bowden.loop(arm, p, d, jointed=True).paths(49)
        cables = []
        for i, path in enumerate([*arcs, *housings]):
            radius = arm.tendon.line / 2 if i < 3 else t.housing_od / 2
            cables.append(strand(unique(path), radius))
        for i, j in combinations(range(len(cables)), 2):
            value = cables[i].min_gap(cables[j], 0.005)
            if value < minimum:
                minimum = value
                offending = i, j
    return minimum, offending


def bank_cord_gap(arm, envelope):
    """Bound every clock angle with a cylinder per component, including sensor space.

    Debit half a sample
    step for distance along each straight cord. Fold is sampled in degrees.
    """
    s = arm.split
    length = arm.links["upper_arm"].length
    route = list(capstan.routes(arm))[1]
    cords = []
    ref = s.counterweight
    for sign in (-1, 1):
        y = ref.lane + sign * ref.channel
        z = ref.radius * sign
        cords.append(((0, y, z), (length, y, z)))
        for fraction in (0, 1):
            cords.append(capstan.strand(arm, route, sign, fraction))
    bounds = {}
    for name, obj in envelope:
        vertices = obj.to_mesh().vert_properties[:, :3]
        x, y, z = vertices.T
        lo, hi, r = bounds.get(name, (math.inf, -math.inf, 0))
        bounds[name] = min(lo, x.min()), max(hi, x.max()), max(r, np.hypot(y, z).max())
    # Only the largest cylinder in each axial interval can govern.
    hull = [
        (lo, hi, r)
        for lo, hi, r in set(bounds.values())
        if not any(a <= lo and hi <= b and R > r for a, b, R in bounds.values())
    ]
    best = math.inf
    fold = np.radians(
        np.unique(np.r_[s.range, np.arange(math.ceil(s.range[0]), s.range[1])])
    )[:, None]
    for line in cords:
        x, y, z = np.linspace(*line, 1025).T
        points = (x - length + 1j * z) * np.exp(1j * fold)
        radial = np.hypot(y, points.imag - s.height)
        for lo, hi, r in hull:
            axial = np.maximum(0, np.maximum(lo - points.real, points.real - hi))
            d = np.hypot(axial, np.maximum(0, radial - r)).min()
            best = min(best, d - math.dist(*line) / 2048)
    return best - arm.capstan.cord / 2
