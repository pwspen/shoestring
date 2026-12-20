"""Screen the assembled roll cartridge, estimate build cost and export trial prints."""

import math
from dataclasses import replace
from pathlib import Path

import manifold3d as mf

from robot.arm import catalog, hubs, mesh, parts, roll
from robot.arm.spec import Arm, SpecError, linkage

PRINTS = {
    "cradle": ("fork_roll_floor", "fork_roll_face", "fork_roll_web", "fork_roll_rib"),
    "pulley": (
        "socket_driven",
        "socket_flange",
        "socket_vane1",
        "socket_vane-1",
        "socket_flag",
    ),
    "cage": ("socket_cage",),
    "lid": ("socket_lid",),
    "collar": ("socket_thrust",),
}


def components(arm: Arm):
    return {
        p.name: p
        for link in ("elbow_hub", "forearm")
        for p in parts.primitives(parts.solids(arm, arm.links[link]))
        if p.name.startswith(("fork_roll", "socket_", "fork_fork"))
    }


def prints(arm: Arm):
    solids = components(arm)
    for name, names in PRINTS.items():
        shapes = []
        for key in names:
            solid = solids[key]
            # Print the cradle at tap drill, show the occupied thread in CAD.
            if key == "fork_roll_floor":
                placed = solid.sheet
                holes = tuple(
                    replace(h, diameter=catalog.load().bolts["m3"].tap_drill)
                    for h in placed.sheet.holes
                )
                solid = replace(
                    solid,
                    sheet=replace(placed, sheet=replace(placed.sheet, holes=holes)),
                )
            shapes.append(mesh._solid(solid))
        model = mf.Manifold.batch_boolean(shapes, mf.OpType.Add)
        if model.volume() <= 0 or len(model.decompose()) != 1:
            raise SpecError(f"disconnected roll print {name}")
        yield name, model


def access(arm: Arm):
    """Driver approach with bank off, and slot endpoints with the fork closed."""
    g = arm.compact
    p = components(arm)
    models = {k: mesh._solid(v) for k, v in p.items()}
    result = {}

    def check(name, x, y):
        gap = x.min_gap(y, arm.bank.setback)
        if gap <= 0:
            raise SpecError(f"roll interference at {name}")
        result[name] = min(result.get(name, math.inf), gap * 1000)

    for i in range(4):
        head = p[f"fork_roll_cover{i}"]
        x, y, z = head.at
        bit = mf.Manifold.cylinder(
            arm.bank.setback, g.driver / 2, quality=mesh.SEGMENTS
        )
        bit = bit.rotate((0, -90, 0)).translate((x - head.size[1] / 2, y, z))
        for key in ("web", "rib", "floor"):
            check("driver to cradle", bit, models["fork_roll_" + key])
    # The two outer tangents stay inside the hull for the entire slot.
    stock = catalog.load().roll
    belt = hubs.roll_belt(arm)
    drive = roll.layout(arm, belt)

    def drum(radius, y, z):
        outside = (radius + stock.belt_depth) / math.cos(math.pi / mesh.SEGMENTS)
        drum = mf.Manifold.cylinder(
            stock.belt[1], outside, quality=mesh.SEGMENTS, center=True
        )
        return drum.rotate((0, 90, 0)).translate((g.belt_x, y, z))

    sweep = mf.Manifold.batch_hull(
        [
            drum(belt.large, 0, arm.links["elbow_hub"].end[2]),
            drum(belt.small, drive.y, drive.z - g.travel),
            drum(belt.small, drive.y, drive.z + g.travel),
        ]
    )
    for k in ("fork_fork+", "fork_fork-"):
        check("belt to ear", sweep, models[k])
    for dz in (-g.travel, 0, g.travel):
        for key in ("web", "flange0", "flange1", "pinion_hub", "rib"):
            tool = models["fork_roll_" + key].translate((0, 0, dz))
            for other in ("flange", "lid", "cage"):
                check(
                    "input to output",
                    tool,
                    models["socket_" + other].translate(arm.links["elbow_hub"].end),
                )
    # Axial reach of a straight jackshaft puller with the bank off.
    # Unload the belt and release the coupling before sliding the shaft.
    shaft = p["fork_roll_jackshaft"]
    r = shaft.size[0]
    path = mf.Manifold.cylinder(shaft.size[1], r, quality=mesh.SEGMENTS)
    path = path.rotate((0, -90, 0)).translate(
        (shaft.at[0] - shaft.size[1] / 2, *shaft.at[1:])
    )
    for key in ("fork_fork+", "fork_fork-"):
        check("shaft extraction to ear", path, models[key])
    # Relative spring rotation, in addition to rigid-body forearm roll.
    steps = math.ceil(arm.arm.roll_stop * 4)
    for i in range(-steps, steps + 1):
        for key in ("vane1", "vane-1", "magnet", "flag"):
            moved = models["socket_" + key].rotate(
                (i * arm.arm.roll_stop / steps, 0, 0)
            )
            for other in ("cage", "lid"):
                check(
                    "paddle to pocket"
                    if key.startswith("vane")
                    else "magnet carrier to aperture",
                    moved,
                    models["socket_" + other],
                )
    return result


def comparison(arm: Arm):
    """Include the same functional parts even where the raised CAD omitted them."""
    arm = linkage(arm)  # Both historical roll mounts used the same rod fork.
    c = catalog.load()
    p, d = c.roll_budget, c.inner_drive
    common = (
        p["servo"]
        + 2
        * (
            p["plate"]
            + p["bearing" + c.roll.shaft_bearing]
            + p["bearing" + c.roll.journal_bearing]
            + p["wrap"]
        )
        + p["shaft"]
        + p["coupling"]
        + p["sensor"]
        + 4 * p["spring"]
        + p["liner"]
        + p["adhesive"]
        + d.price_belt
    )

    def mass(design):
        return sum(
            s.mass
            for link in ("elbow_hub", "forearm")
            for s in parts.solids(design, design.links[link])
        )

    raised = replace(arm, compact=replace(arm.compact, enabled=False))
    # Use the same allowance for unmodelled prints in the old budget.
    allowance = (
        sum(s.mass for s in components(arm).values() if s.material == "petg")
        * p["print_kg"]
    )
    old = (
        common
        + allowance
        + d.price_old
        + 2 * p["strap"]
        + 4 * (p["screw"] + p["nut"] + p["pad"])
    )
    new = common + allowance + d.price_pulley + 8 * p["screw"]
    return old, new, 1000 * (mass(raised) - mass(arm))


def report(arm: Arm):
    c, g = catalog.load(), arm.compact
    belt = hubs.roll_belt(arm)
    m = roll.layout(arm, belt)
    s = c.roll_spring
    j = arm.joints[arm.index["forearm_roll"]]
    k = arm.arm.series_stiffness * j.ratio**2
    torque = k * math.radians(arm.arm.roll_stop)
    pull = 2 * g.pretension
    width = c.bearings[c.roll.shaft_bearing].width
    over = g.belt_x - m.shaft_start - 1.5 * width
    reaction = pull * (1 + over / width)
    bending = 32 * pull * over / (math.pi * c.roll.pinion_bore**3)
    pitch = arm.arm.roll_bearings[1] - arm.arm.roll_bearings[0]
    payload = 9.81 * (
        arm.links["forearm"].length + g.load_reach - sum(arm.arm.roll_bearings) / 2
    )
    rear = payload / pitch + pull * (1 + (arm.arm.roll_bearings[0] - g.belt_x) / pitch)
    bond = torque / (math.tau * (arm.tube.outer / 2) ** 2 * arm.arm.roll_pack)
    mean = s.outer - s.wire
    index = mean / s.wire
    wahl = (4 * index - 1) / (4 * index - 4) + 0.615 / index
    stress = wahl * 8 * m.spring_force * mean / (math.pi * s.wire**3)
    # The pretension screen is valid only while the slack side remains taut.
    peak_force = torque / (belt.large * arm.arm.roll_efficiency)
    hub_length = (
        m.shaft_start
        + c.inner_drive.shaft
        - (g.belt_x + c.roll.pinion_face / 2 + g.lash)
    )
    shaft_bond = arm.motors[j.motor].peak / (
        math.tau * (c.roll.pinion_bore / 2) ** 2 * hub_length
    )

    # Required pitch path at the slot ends, before belt stretch.
    def path_change(dz):
        centres = math.hypot(m.y, arm.links["elbow_hub"].end[2] - m.z - dz)
        wrap = 2 * math.acos((belt.large - belt.small) / centres)
        return 1000 * (replace(belt, centres=centres, wrap=wrap).length - belt.length)

    old, new, saved = comparison(arm)
    return "\n".join(
        [
            "# Forearm roll fit study",
            "",
            "**HOLD fabrication, purchasing and power.** Verify fits, spring endurance, preload and retention per hardware/roll.md.",
            "",
            f"Historical linkage fork, raised vs compact, USD {old:.2f} vs {new:.2f}. Modelled fork plus forearm saves {saved:.1f} g. The old model omits its outboard carrier and coupling mass.",
            f"Only the B&B pulley and belt are list prices (USD {c.inner_drive.price_pulley + c.inner_drive.price_belt:.2f} compact). Other allowances are in catalog.toml. Same print allowance for both. Excludes labour, finishing, shipping, tax and tooling.",
            "",
            "Mount only, including the two bearing plates. Raised uses 2 plates, 2 straps, 4 pads, 4 screws and 4 nuts (16). Compact uses 2 identical plates, 1 cradle, 4 kit screws and 4 cover screws (11). Including 24 shared items gives 40 vs 35 pieces. Count one servo, shaft, coupling assembly, pinion, belt, liner, wheel, cage, lid, board and magnet, four bearings, two wraps, three collars and four springs. Excludes consumables and the unresolved raised carrier.",
            "",
            "## Drive and installation",
            "",
            f"{belt.centres * 1000:.2f} mm centres, {belt.wrap * c.inner_drive.pinion / math.tau:.2f} pinion teeth in mesh, {m.wall * 1000:.2f} mm root wall before tolerances.",
            f"Slot ends change required pitch length by {path_change(g.travel):+.2f} to {path_change(-g.travel):+.2f} mm. Measure tension directly. Do not set by position.",
            *[f"- {label} gap {gap:.3f} mm" for label, gap in access(arm).items()],
            "",
            f"At rated torque the span difference is {m.span_force:.1f} N. At {g.pretension:g} N initial tension the slack side retains {g.pretension - m.span_force / 2:.1f} N. Stall needs {m.overload:.1f} N difference and exceeds the taut-belt model. Verify tension and limit current.",
            f"The spring limit needs {peak_force:.0f} N span difference. Keeping both spans taut would require over {peak_force / 2:.0f} N initial tension per side, with at least {reaction * peak_force / pull:.0f} N near bearing reaction in the parallel-span estimate. Do not raise preload on this basis.",
            f"Shaft coupling engagement {hub_length * 1000:.2f} mm. A full cylindrical bond alone would need {shaft_bond / 1e6:.1f} MPa average shear at servo stall. Qualify a torque-only coupling before use.",
            f"Two {c.roll.shaft_bearing}s at {width * 1000:g} mm spacing, {over * 1000:.1f} mm overhang. At {pull:g} N radial load, near reaction ≤{reaction:.0f} N and shaft bending ≤{bending / 1e6:.0f} MPa. Four clamp screws need ≥{pull / (4 * g.friction):.0f} N each for sliding alone at μ={g.friction:g}. Check creep, moments and thread pullout.",
            f"A 1 kg tip load {g.load_reach * 1000:g} mm beyond wrist adds {payload:.2f} N·m. Including belt load gives about {rear:.0f} N at the rear {c.roll.journal_bearing} before self-weight and impact.",
            "",
            "## Spring and reader",
            "",
            f"Four {s.rate / 1000:g} N/mm springs at {g.arm * 1000:g} mm give {k:g} N·m/rad near centre. Target ±{torque:.2f} N·m. At ±{arm.arm.roll_stop:g}° travel is ±{m.stroke * 1000:.2f} mm at the centreline. Minimum compression {(s.free - g.installed - m.stroke) * 1000:.2f} mm, solid margin {m.solid_margin * 1000:.2f} mm.",
            f"Peak spring load {m.spring_force:.1f} N, estimated corrected wire shear {stress / 1e6:.0f} MPa. Require vendor fatigue data. Full-circumference cage bond needs {bond / 1e6:.2f} MPa average shear at target torque. Test slip and peel on coupons.",
            f"Hall travel {m.reader_span * 1000:.2f} mm peak to peak, nominal face gap {g.read_gap * 1000:.2f} mm. Verify both limits including axial play, monotonicity, drift and sensor range.",
            "",
        ]
    )


def write(arm: Arm, folder: Path):
    import trimesh

    (folder / "prints").mkdir(parents=True, exist_ok=True)
    (folder / "roll.md").write_text(report(arm))
    for name, body in prints(arm):
        data = body.scale(1000).to_mesh()
        model = trimesh.Trimesh(data.vert_properties[:, :3], data.tri_verts)
        model.export(folder / "prints" / f"HOLD_roll_{name}.stl")
