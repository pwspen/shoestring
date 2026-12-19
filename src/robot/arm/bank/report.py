"""Generate diagnostics and fit prints directly from the installed forearm."""

import csv
import json
from dataclasses import astuple, fields

from robot.arm import catalog
from robot.arm.bank import cradle_check, export, hall, inertia, sensor_view
from robot.arm.bank import idler_check as check
from robot.arm.sheet import dxf
from robot.arm.spec import SpecError


def report(m, rows, neighbor, result):
    length, pack, gaps = result
    l = m.layout
    mass = inertia.estimate(m)
    _, lift, elbow = mass.added(l.arm, 90, 90)
    yield "# Standard arm · rolling forearm"
    yield ""
    yield "**Hold fabrication and ordering.** See hardware/bank.md for assumptions and bench checks."
    yield ""
    yield f"Six stations, Ø{m.clearance_diameter * 1000:g} × {pack.length * 1000:g} mm including radial reserve. Mid-stroke mass {mass.mass * 1000:.2f} g includes {l.bank.extras * 1000:g} g hardware allowance. Centre {-mass.center[0] * 1000:.2f} mm aft of elbow."
    yield ""
    yield f"Added inertia at 90° lift and fold, kg·m². Shoulder {lift:.5f}, elbow {elbow:.5f}, roll {mass.tensor[0, 0]:.6f}."
    yield ""
    c = m.cradle
    yield f"Per station, seat the servo in Saddle.stl with {c.fit:g} mm per face. Through-bolt the gusset to the plate with M3 × {c.anchor_length:g}. Servo_clamp.stl takes two M3 × {c.length:g} into side-loaded nuts. Plunger.stl slides in the integral guide. See cartridge.json for driver access."
    yield ""
    g = m.guide
    yield f"Printed key {g.key[0] * 1000:g} × {g.key[1] * 1000:g} mm R{g.corner * 1000:g}. Two {m.land:g} mm lands spaced {m.span:g} mm centre to centre. Clearance per face {g.play * 1000:g} mm on the lands, {g.relief * 1000:g} mm elsewhere."
    yield ""
    yield from m.ring.report()
    yield ""
    yield from hall.report(m)
    yield ""
    yield "## Travel and fit"
    yield ""
    yield f"Ø{l.bank.bore * 1000:g} mm plug clears {length * 1000:.1f} mm through roll. Independent swept station gap ≥ {neighbor:.2f} mm. Arm clearances in mm"
    yield ""
    for label, value in gaps.items():
        yield f"- {label} {value:.2f}"
    yield ""
    yield f"At {m.travel:g} mm sensor travel the two legs absorb up to {2 * m.travel:g} mm, leaving {l.bank.pull * 1000:g} mm nominal useful pull. {len(rows)} samples across stroke and winding. Peak fleet {max(abs(r.fleet) for r in rows):.2f}°. Check actual groove tracking under load."
    yield ""
    yield f"{m.spring.part} at {m.guide.preload * 1000:g} mm preload gives {min(r.tension for r in rows):.1f}–{max(r.tension for r in rows):.1f} N ideal tension up to the stops. Reserve above solid {m.reserve:.2f} mm. Verify cyclic rating."
    yield ""
    yield f"At {m.guide.tension:g} N line tension, peak axle force {max(r.resultant for r in rows):.1f} N and lateral component {max(r.side for r in rows):.2f} N. At friction coefficient {m.guide.friction:g} and {m.guide.offset * 1000:g} mm spring offset the estimated one-way tension error reaches {max(r.drag for r in rows):.2f} N. Excludes bearing drag, wear and gravity."
    yield ""
    yield "| Nominal stress MPa | At test tension | Full spring force |"
    yield "|---|---:|---:|"
    full = m.spring.rate * (m.guide.preload + m.guide.travel)
    maximum = check.strength(m, full)
    for name, v in check.strength(m, 2 * m.guide.tension).items():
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


def generate(folder, arm):
    m = arm.bank_model
    m.ring.access(m)
    cradle_check.access(m)
    gap = check.envelopes(m)
    check.check_tracking(m)
    result = check.installation(m)
    rows = check.screen(m)
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "ring.dxf").write_text(dxf(m.ring.outline))
    (folder / "sensing.json").write_text(
        json.dumps(sensor_view.script(m), indent=1) + "\n"
    )
    (folder / "cartridge.json").write_text(
        json.dumps(cradle_check.script(m), indent=1) + "\n"
    )
    hall.write(m, folder / "hall.csv")
    with (folder / "stroke.csv").open("w", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(field.name for field in fields(check.Sample))
        writer.writerows(astuple(row) for row in rows)
    for part in m.prints:
        solid = part.solid
        mesh = export.mesh(solid)
        if len(solid.decompose()) != 1 or not mesh.is_volume:
            raise SpecError(f"invalid forearm print {part.name}")
        mesh.apply_translation(-mesh.bounds[0])
        mesh.export(folder / (part.name + ".stl"))
    summary = folder / "fit.md"
    summary.write_text("\n".join(report(m, rows, gap, result)) + "\n")
    return summary
