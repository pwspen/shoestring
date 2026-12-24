"""Build both inspection poses and the editable split arm assembly."""

from dataclasses import replace
from pathlib import Path

from robot.arm import (
    balance,
    cad,
    capstan,
    catalog,
    hubs,
    lift_study,
    parts,
    spec,
    stops,
)
from robot.arm.split import (
    bank,
    check,
    export,
    holding,
    passive,
    payload,
    shaft,
    springs,
    tension,
    wrist,
)
from robot.arm.split import layout as split_layout
from robot.arm.vision import inertia as camera_inertia


def report(arm, rows):
    base = spec.load()
    angle = stops.cushions(base)[2].commands[0]
    before, after = (check.measures(a, angle, angle) for a in (base, arm))
    yield "# Split elbow study · HOLD"
    yield ""
    yield f"Closed pinch at {angle}° lift and fold, straight wrist. Empty, other axes locked. Gravity before assistance. Drive hold includes capstan coupling and the installed springs at their default posts. Loaded uses a 1 kg point at pinch."
    yield ""
    yield "| Measure | Standard | Split | Change |"
    yield "|---|---:|---:|---:|"
    for label, key, i in (
        ("Mass beyond turret (kg)", "mass", 0),
        ("Elbow outward (kg)", "mass", 1),
        ("Lift inertia (kg m²)", "inertia", 0),
        ("Elbow inertia (kg m²)", "inertia", 1),
        ("Loaded elbow inertia (kg m²)", "loaded", 1),
        ("Roll inertia (kg m²)", "inertia", 2),
        ("Lift gravity (Nm)", "gravity", 0),
        ("Elbow gravity (Nm)", "gravity", 1),
        ("Lift drive hold (Nm)", "lift_hold", 0),
        ("Loaded lift drive hold (Nm)", "lift_hold", 1),
        ("Loaded elbow drive hold (Nm)", "elbow_hold", 1),
    ):
        old, new = before[key][i], after[key][i]
        yield f"| {label} | {old:.6f} | {new:.6f} | {new / old - 1:+.1%} |"
    yield ""
    lift, elbow = (parts.torque_limits(arm, j)[0] for j in arm.joints[1:3])
    yield f"Rated drive outputs are {lift:g} Nm lift and {elbow:g} Nm elbow."
    yield ""
    upper, fore = (arm.links[key].length for key in ("upper_arm", "forearm"))
    yield f"Both finished tubes {arm.tube.length * 1000:g} mm. Joint spans {upper * 1000:g} and {fore * 1000:g} mm. Nominal reach {arm.reach * 1000:g} mm."
    lift_kg, elbow_kg = holding.horizontal_limits(arm)
    wrist_kg = next(kg for p, d, r, kg in rows if p == d == r == 0)
    yield f"Horizontal closed pinch, zero roll. Continuous static limits are {lift_kg:.2f} kg at lift, {elbow_kg:.2f} kg at elbow and {wrist_kg:.2f} kg at the wrist. Grip and dynamic loads excluded."
    bodies, _ = cad.assembly(arm, three_finger=True)
    installed = sum(p.material != "tendon" for group in bodies.values() for p in group)
    yield f"Installed CAD bodies excluding tendon segments {installed}. Includes mass allowances and grouped hardware."
    yield ""
    yield from tension.report(
        arm, check.loads(arm)["Reference slack side at nominal peak (N)"]
    )
    yield "## Shoulder packaging"
    yield ""
    layout = hubs.layout(arm)
    plane = hubs.elbow_plane(arm)
    c = arm.capstan
    stock = catalog.load()
    bolt = stock.bolts["m3_low"]
    float_y = hubs.elbow_stack(arm).thin_play / 2
    head_gap = layout.fork_inner - layout.outer - layout.t - bolt.head[1] - float_y
    gap = (
        plane
        - c.width / 2
        - c.journal_length
        - hubs.lift_return(arm)
        - stock.sheets[c.rim].thickness
    )
    yield f"Motor faces {(layout.lift_face - layout.elbow_face) * 1000:.2f} mm apart. Powered elbow plane at −{1000 * plane:.2f} mm. {c.return_discs} lift journal layers. {gap * 1000:.2f} mm between rotating ends before fasteners."
    yield ""
    yield f"Install fork bolts before closing ears. Head clearance after axial float {1000 * head_gap:.3f} mm. Verify availability, torque access, socket OD, plate flatness and clip service. Printed RH pinions are fit samples only."
    yield ""
    yield "Worst aligned static reaction estimates with 1 kg, full spring ratings and opposed line preload. No credit for 688s. Verify load sharing and deflection."
    yield ""
    for key, force in capstan.bearing_loads(arm).items():
        yield f"- {key} = {force:.0f} N"
    yield ""
    yield from lift_study.installed_report(arm)
    yield ""
    count, sheets, mass, inertia, back = check.turret_metrics(arm)
    yield f"Turret only, excluding links and pedestal. {count} modeled solids including {sheets} sheets, {mass:.3f} kg, {inertia:.5f} kg m² about pan, {back * 1000:.1f} mm rear projection including coils."
    yield ""
    box = arm.split.shoulder
    depth, width, wall = box.upright
    spacing = box.top - box.bottom
    hook = (
        spacing
        - box.eye
        - arm.balance.pulley
        - max(high.length for _, _, high in balance.stock_ranges(arm))
    )
    yield f"Uprights {depth * 1000:g} × {width * 1000:g} × {wall * 1000:g} mm, length {(spacing + 2 * box.land) * 1000:g} mm. Shaft spacing {spacing * 1000:g} mm. Shortest full-stretch hook clearance to pitch circle {hook * 1000:.2f} mm."
    yield "See shoulder.glb and HOLD_upright_drill.dxf. Verify sleeve seating, axial retention and the rib seats before loading."
    yield ""
    yield "## Fixed spring screen · HOLD"
    yield ""
    yield "| Spring | Post mm | Cable mm | Rate N/m | Eye spacing mm | Tension N | Peak return N | Stiff corner / limit N |"
    yield "|---|---:|---:|---:|---:|---:|---:|---:|"
    for spring, low, high in balance.stock_ranges(arm):
        part = f"{spring.count} × {spring.part}" if spring.count > 1 else spring.part
        yield f"| {part} | {spring.minimum * 1000:g} | {spring.cable * 1000:g} | {spring.rate:g} | {low.length * 1000:.1f}–{high.length * 1000:.1f} | {low.tension:.1f}–{high.tension:.1f} | {high.return_load:.1f} | {spring.high_pull(high.length):.2f} / {spring.max_load:.2f} |"
    yield ""
    bias = arm.split.counterweight.bias
    yield f"Lines are fitted to {bias[0] * 1000:.0f} g (lift) and {bias[1] * 1000:.0f} g (forearm) at the pinch, using the installed point masses. Twin lift coils hang on their own lines from both straps. The forearm line keeps clear of the lift spacer sweep, which limits how closely it can follow its load."
    yield ""
    yield from springs.lines(arm)
    yield ""
    yield "Isolated static return loads only. Rigid shaft supports, separate gross-section cantilever fixed at the top bolt row, frictionless two-bolt groups. Excludes guide and lower anchor reactions, joint slip, local wall deformation and dynamic loads."
    yield ""
    for label, value in check.tie_loads(arm).items():
        yield f"- {label} = {value:.3f}"
    yield ""
    yield "Measure load and trim all three lines before use. Stiff corner assumes nominal initial tension. Verify cord tension, terminations, yoke, flange, journal, cross tube and post strength."
    yield ""
    bare = replace(arm, split=replace(arm.split, cable_gap=0))
    yield f"Absolute forearm floor {arm.drive.crank_min:g}° lift minus fold. The forearm spring cable keeps {arm.split.cable_gap * 1000:g} mm to the lift spacer sweep down to {split_layout.crank_floor(arm):.1f}° and would touch at {split_layout.crank_floor(bare):.1f}°."
    yield ""
    yield "## Wrist load limits"
    yield ""
    pitch, side, roll, mass = min(rows, key=lambda row: row[3])
    yield "Horizontal forearm, closed pinch, with adjustable preload and guide friction. Excludes object slip, acceleration and grip strength."
    yield ""
    for kg in (0, 1):
        failed = sum(row[3] < kg for row in rows)
        yield f"- At {kg} kg, {failed} of {len(rows)} sampled poses exceed wrist tension limits."
    if mass >= 0:
        yield f"- Lowest static wrist limit is {mass:.3f} kg at {pitch:g}° pitch, {side:g}° deviation and {roll:g}° roll."
    yield ""
    joint_rows = list(payload.limits(arm, include_roll=True))
    yield "Locked-bank comparison including rated roll, gravity and tendon reaction with free pinch and adjustable wrist preload. Excludes seating force, friction at new guides and object contact."
    for kg in (0, arm.split.counterweight.bias[0], 1):
        failures = sum(limit < kg for *_, limit in joint_rows)
        yield f"- At {kg:g} kg, {failures} of {len(joint_rows)} samples exceed combined limits."
    weakest = min(joint_rows, key=lambda row: row[-1])
    yield f"- Lowest combined limit {weakest[-1]:.3f} kg at pitch {weakest[0]:g}°, deviation {weakest[1]:g}°, roll {weakest[2]:g}°."
    yield ""
    for lag in (-8, 0, 8):
        limit = min(
            row[-1] for row in payload.limits(arm, include_roll=True, lag_deg=lag)
        )
        yield f"- Prescribed {lag}° relative lag, minimum combined limit {limit:.3f} kg. Static snapshot only, excludes acceleration."
    yield ""
    yield "## Passive actuator bank and internal roll shaft"
    yield ""
    s = arm.split
    m, centre, tensor = parts.mass_properties(list(bank.components(arm)))
    roll = tensor[0][0] + m * (centre[1] ** 2 + centre[2] ** 2)
    start, end = shaft.ends(arm)
    rotor = next(p for p in shaft.rotor(arm) if p.name == "torque_tube")
    yield f"Aluminum shaft {(end - start) * 1000:.2f} mm, {rotor.mass * 1000:.1f} g, {shaft.stiffness(arm):.1f} Nm/rad. In series with the rear pack, {shaft.series(arm):.2f} Nm/rad. HOLD bearing retention, bonded joints and sensing."
    yield f"Bank {m * 1000:.1f} g including {s.allowance * 1000:g} g for harness and retention and {arm.bank.count} × {s.sensor_mass * 1000:g} g reserved for sensors. No sensor hardware selected."
    yield f"Free bank inertia {roll:.6f} kg m². Shaft-side roll inertia is {after['inertia'][2]:.6f} kg m²."
    yield f"Estimated oil damping {passive.damping(arm):.4f} Nm s/rad plus {s.bank_drag:g} viscous drag, {s.bank_friction:g} Nm dry friction, {s.wire_rate:g} Nm/rad wiring and {1000 * s.bank_delay:g} ms encoder delay. Run mise run split-bank for the Newton comparison."
    yield f"Assumed line compliance {s.line_compliance * 1000:g} mm/N and minimum tension {s.minimum_tension:g} N. Verify take-up, losses, sensor range and bearing retention. No measured tension feedback."
    yield ""
    yield "Nominal tendon exits from the downstream spaces, forearm frame."
    yield ""
    yield "| Station | X mm | Y mm | Z mm |"
    yield "|---|---:|---:|---:|"
    for i, point in wrist.sensor_exits(arm):
        yield f"| {i + 1} | " + " | ".join(f"{v * 1000:.2f}" for v in point) + " |"
    yield ""
    yield "## Travel and tracking"
    yield ""
    yield "Roll-dependent line lengths and loads use ±76° relative travel as a locked-bank screen. A jam beyond this range is unchecked."
    yield ""
    metrics = (
        check.packing(arm) | check.loads(arm) | check.tracking(arm) | check.routes(arm)
    )
    metrics["Cable to cable gap, capped at 5 mm (mm)"] = check.cable_gaps(arm)[0] * 1000
    for label, value in metrics.items():
        yield f"- {label} = {value:.4f}"
    worst = check.measures(arm, pitch=arm.tripod.axis_limits[0])["roll_load"]
    yield f"- Roll gravity at full pitch with 1 kg pinch, worst gravity direction = {worst:.3f} Nm"
    yield ""
    yield "## Elbow stops"
    yield ""
    yield f"HOLD powered use. No mechanical extension stop. {s.range[0]:g}° is a simulation and clearance bound only. Command {s.command[0]:g}–{s.command[1]:g}°."
    yield ""
    yield "Illustrative 3 rad/s impact with 1 kg, peak drive continuing into the pad. Mean load only. Excludes gravity and coupled motion."
    yield ""
    travel, energy, force, pressure = check.closed_impact(arm, after["loaded"][1])
    yield f"- Closed · {travel:.2f}° crush · {energy:.2f} J kinetic · {force:.0f} N · {pressure:.2f} MPa nominal flat area"
    rear, front = passive.stations(arm)
    race = catalog.load().bearings[s.race]
    load = force * (s.closed_face[0] - rear - race.width / 2) / (front - rear)
    yield f"- Front {s.race} mean radial reaction {load:.0f} N vs provisional static {race.static_load:.0f} N. HOLD peak load, line contact, spoke bending and bond strength."
    yield ""
    yield "## Sampled minimum clearances"
    yield ""
    gaps = check.clearance(arm)
    for label, (distance, a, b) in gaps.items():
        detail = f" ({a} / {b})" if a else " or more"
        yield f"- {label} = {distance * 1000:.3f} mm{detail}"
    yield ""
    yield from camera_inertia.report(arm)
    yield ""
    yield "See hardware/split.md for coverage and limitations. Hold all cutting, ordering and powered motion."


def generate(arm: spec.Arm, path: Path) -> dict:
    """Write the three-finger CAD script and its inspection files together."""
    folder = path.parent
    export.write(arm, folder)
    expected = cad.write(arm, path, three_finger=True)
    print(
        f"{path}: split elbow and three-finger hand, including floor references",
        expected,
    )
    rows = list(payload.limits(arm))
    export.wrist_plot(rows, folder)
    text = "\n".join(report(arm, rows)) + "\n"
    (folder / "report.md").write_text(text)
    print(text)
    return expected
