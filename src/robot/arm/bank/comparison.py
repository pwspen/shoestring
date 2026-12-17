"""Generate the side-by-side moving motor and moving idler study."""

import csv
import json
import math
from dataclasses import astuple, fields
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import trimesh

from robot.arm import catalog, spec
from robot.arm.bank import base, detail, export, hall, inertia, sensor_view
from robot.arm.bank import idler_check as check
from robot.arm.bank.cartridge import helix
from robot.arm.bank.fixed import Fixed
from robot.arm.bank.mount import BankModel
from robot.arm.sheet import dxf

OFFSET = 95  # mm between the drawing centre and each roll axis


def script(original, trial):
    steps = []
    created = set()
    for model, prefix, x in ((original, "", -OFFSET), (trial, "Fixed ", OFFSET)):
        commands = export.script(model)["commands"]
        for step in commands:
            op = step["command"]
            p = step["params"]
            if op.startswith("view."):
                continue
            if op == "material.create":
                if p["name"] in created:
                    continue
                created.add(p["name"])
            elif prefix:
                p = dict(p)
                for field in ("bodies", "targets"):
                    if field in p:
                        p[field] = [prefix + name for name in p[field]]
                for field in ("body_name", "name"):
                    if field in p:
                        p[field] = prefix + p[field]
            steps.append({"command": op, "params": p})
        names = [prefix + name for name, _, _, _ in model.cad_materials()]
        steps.append(
            {
                "command": "solid.move",
                "params": {
                    "name": prefix + "plate datum",
                    "bodies": names,
                    "translate": [x, 0, 0],
                },
            }
        )
    steps.append(
        {
            "command": "view.apply",
            "params": {
                "camera": {
                    "target": [0, 0, 46],
                    "yaw": 0.13,
                    "pitch": 0.44,
                    "distance": 486,
                    "fov": 0,
                }
            },
        }
    )
    return {"commands": steps}


def models(arm=None):
    arm = arm or spec.load()
    if arm.fixed_bank:
        return BankModel(arm), arm.bank_model
    return arm.bank_model, Fixed(arm)


def write_cad(folder, original, trial):
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / "compare.json"
    path.write_text(json.dumps(script(original, trial), indent=1) + "\n")
    return path


def add(scene, part, shape, index, offset, angle):
    mesh = export.mesh(shape)
    mesh.visual.face_colors = trimesh.visual.color.hex_to_rgba(part.color)
    mesh.apply_transform(
        trimesh.transformations.rotation_matrix(math.radians(angle), [0, 0, 1])
    )
    mesh.apply_translation([offset, 0, 0])
    mesh.apply_scale(0.001)
    scene.add_geometry(mesh, node_name=f"{index} {part.name}")


def baseline_scene(original):
    scene = trimesh.Scene()
    samples = {}
    for i, p, a in original.instances():
        if i:
            l = original.layout.channel(i - 1)
            if l.pitch not in samples:
                samples[l.pitch] = detail.detailed(
                    l, l.stroke / 2, l.turns / 2, original.stations[i - 1]
                )
            if p.name == "Outlet":
                continue
            shape = samples[l.pitch][p.name]
        else:
            shape = p.solid
        add(scene, p, shape, "Sliding " + str(i), -OFFSET, a)
    return scene


def pose(reference, trial, fraction):
    scene = reference.copy()
    samples = {}
    for p in trial.fixed:
        add(scene, p, p.solid, "Fixed", OFFSET, 0)
    t = trial.travel * fraction
    for i in range(6):
        l = trial.layout.channel(i)
        walk = (fraction - 0.5) * l.walk
        parts = list(trial.station(l, t, walk))
        solids = {p.name: p.solid for p in parts}
        if l.pitch not in samples:
            samples[l.pitch] = check.tracking(trial, l, t, walk, solids)
        solids["Tendon"], solids["Winder"] = samples[l.pitch]
        wire = trial.spring.wire * 1000
        rise = (trial.spring.free - trial.study.preload) * 1000 - t - wire
        coil = helix((trial.spring.outer - trial.spring.wire) * 500, rise / 8, 8)
        solids["Spring"] = detail.strand(
            coil + [trial.x, 0, trial.seat + wire / 2], wire / 2
        )
        for p in parts:
            if p.name not in {"Outlet", "Wrap"}:
                add(scene, p, solids[p.name], "Fixed " + str(i + 1), OFFSET, i * l.step)
    return scene


def counts(model):
    # Count every discrete modeled part, including each board and Hall package.
    return sum(
        p.name not in {"Tendon", "Outlet", "Spindle", "Wrap", "Connector"}
        for _, p, _ in model.instances()
    )


def report(original, m, rows, neighbor, result):
    length, pack, gaps = result
    l = m.layout
    baseline = original.layout.bank
    current = inertia.estimate(original)
    trial = inertia.estimate(m)
    yield "# Fixed servos with six independent moving pulleys"
    yield ""
    yield "**Fit study only. Hold fabrication and ordering.** Left is the sliding-servo reference at mid stroke. Right is the fixed-servo bank. See fixed-bank.md for assumptions and bench checks."
    yield ""
    yield "| Mid-stroke properties and full motion bounds | Sliding servos | Fixed servos |"
    yield "|---|---:|---:|"
    diameter = m.clearance_diameter
    for label, a, b, decimals in (
        ("Clearance diameter mm", baseline.diameter * 1000, diameter * 1000, 0),
        ("Axial allocation mm", baseline.length * 1000, pack.length * 1000, 0),
        ("Modeled parts", counts(original), counts(m), 0),
        ("Mass g", current.mass * 1000, trial.mass * 1000, 1),
        ("COM aft of elbow mm", -current.center[0] * 1000, -trial.center[0] * 1000, 1),
        ("Roll kg·m²", current.tensor[0, 0], trial.tensor[0, 0], 6),
        (
            "Elbow kg·m²",
            current.added(l.arm, 90, 90)[2],
            trial.added(l.arm, 90, 90)[2],
            5,
        ),
        (
            "Shoulder at 90° lift and fold kg·m²",
            current.added(l.arm, 90, 90)[1],
            trial.added(l.arm, 90, 90)[1],
            5,
        ),
    ):
        yield f"| {label} | {a:.{decimals}f} | {b:.{decimals}f} |"
    yield ""
    yield f"Same {baseline.extras * 1000:g} g hardware allowance per assembly. The fixed bank includes connector space. The sliding model omits leads. Fixed bank swept radius rounded up to {pack.radius * 1000:g} mm before {l.bank.radial_reserve * 1000:g} mm radial reserve. Axial bounds run from the clamp to the relaxed pulley lip."
    yield ""
    yield from m.ring.report()
    yield ""
    yield from hall.report(m)
    yield ""
    yield "## Travel and fit"
    yield ""
    yield f"Ø34 mm plug clears {length * 1000:.1f} mm through roll. Independent swept station gap ≥ {neighbor:.2f} mm. Arm clearances in mm"
    yield ""
    for label, value in gaps.items():
        yield f"- {label} {value:.2f}"
    yield ""
    yield f"At {m.travel:g} mm sensor travel the two legs absorb up to {2 * m.travel:g} mm, leaving {l.bank.pull * 1000:g} mm nominal useful pull. {len(rows)} samples across stroke and winding. Peak fleet {max(abs(r.fleet) for r in rows):.2f}°. Check actual groove tracking under load."
    yield ""
    yield f"{m.spring.part} at {m.study.preload * 1000:g} mm preload gives {min(r.tension for r in rows):.1f}–{max(r.tension for r in rows):.1f} N ideal tension up to the stops. Reserve above solid {m.reserve:.2f} mm. Verify cyclic rating."
    yield ""
    yield f"At {m.study.tension:g} N line tension, peak axle force {max(r.resultant for r in rows):.1f} N and lateral component {max(r.side for r in rows):.2f} N. At friction coefficient {m.study.friction:g} and {m.study.offset * 1000:g} mm spring offset the estimated one-way tension error reaches {max(r.drag for r in rows):.2f} N. Excludes bearing drag, wear and gravity."
    yield ""
    yield "| Nominal stress MPa | At test tension | Full spring force |"
    yield "|---|---:|---:|"
    full = m.spring.rate * (m.study.preload + m.study.travel)
    maximum = check.strength(m, full)
    for name, v in check.strength(m, 2 * m.study.tension).items():
        yield f"| {name} | {v:.2f} | {maximum[name]:.2f} |"
    yield ""
    yield "Stop rows apply the entire indicated force to the pin as a separate static case. Impact and servo stall can exceed these forces."
    yield ""
    motor = l.arm.motors["sts3215"]
    rating = catalog.load().bearings["625"].static_load
    yield f"625 static rating {rating:g} N. Ideal motor limits at each pitch follow. Stall is a fault case. Pin reaction assumes the full spring force already acts at the compressed stop. No shock multiplier."
    yield ""
    for channel in check.channels(m):
        limit = motor.continuous * 1000 / channel.radius
        stall = 2 * motor.peak * 1000 / channel.radius
        yield f"- Ø{2 * channel.radius:g} mm rated line {limit:.1f} N, stall axle up to {stall:.1f} N, stop reaction {max(0, stall - full):.1f} N."


def generate(folder, arm=None):
    original, trial = models(arm)
    trial.ring.access(trial)
    gap = check.envelopes(trial)
    check.check_tracking(trial)
    result = check.installation(trial)
    rows = check.screen(trial)
    files = [write_cad(folder, original, trial)]
    bank = folder / "bank.json"
    bank.write_text(json.dumps(export.script(trial), indent=1) + "\n")
    plate = folder / "nose.dxf"
    plate.write_text(dxf(base.plate(trial.layout)))
    files.extend((bank, plate))
    section = folder / "sensing.json"
    section.write_text(json.dumps(sensor_view.script(trial), indent=1) + "\n")
    outline = folder / "ring.dxf"
    outline.write_text(dxf(trial.ring.outline))
    table = folder / "hall.csv"
    hall.write(trial, table)
    files.extend((section, outline, table))
    reference = baseline_scene(original)
    for f, name in ((0, "relaxed"), (0.5, "compare"), (1, "loaded")):
        path = folder / (name + ".glb")
        pose(reference, trial, f).export(path)
        files.append(path)
    csv_path = folder / "stroke.csv"
    with csv_path.open("w", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(field.name for field in fields(check.Sample))
        writer.writerows(astuple(row) for row in rows)
    summary = folder / "fit.md"
    summary.write_text("\n".join(report(original, trial, rows, gap, result)) + "\n")
    path = folder / "compare.zip"
    with ZipFile(path, "w", ZIP_DEFLATED) as archive:
        for item in [*files, summary, csv_path, Path("hardware/fixed-bank.md")]:
            archive.write(item, item.name)
    return path


if __name__ == "__main__":
    print(generate(Path("build/fixed")))
