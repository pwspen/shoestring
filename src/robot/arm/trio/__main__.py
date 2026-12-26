"""Build a checked fit pack without talking to any motors or printers."""

import csv
import json
from dataclasses import replace
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np

from . import anchor, links, topology, traction
from .assembly import anchor_coupon, groove_coupon, nut_coupon, orient, prints, scene
from .check import LABELS, check_tools, lift_sweep, motor_alignment, sweep
from .drive import select
from .layout import AXLE, ZERO, P, R
from .stress import seat, socket_cheek, study


def build(root, optimized=None, support=None):
    folder = root / ("trio-rotor" if optimized else "trio")
    folder.mkdir(parents=True, exist_ok=True)
    d = select()
    if optimized:
        from . import rotor

        selected = optimized[1]
        length = selected["records"][selected["selected"]]["outlet_length"]
        d = replace(rotor.offset_drive(d), outlet_length=length)
    gaps = [d.exit_gap(wheel) for wheel in (1, 2)]
    mouths = [2 * (d.groove + P.groove_wall * d.flare(wheel)) for wheel in (1, 2)]
    if optimized and (P.rotor_eye <= d.cord or min(d.margins()[:2]) <= 0):
        raise ValueError("Cord too large for the inner eye or wheel edges")
    if min(gaps) <= 0 or mouths[0] >= d.lead:
        raise ValueError("Groove exit blocked or pinion turns merged")
    parts = prints(d, support)
    fore = None
    if optimized:
        parts["drum"], analysis = optimized
        chosen = analysis["records"][analysis["selected"]]
        if not 0 < chosen["grams"] <= P.rotor_mass_limit:
            raise ValueError("Selected rotor exceeds print budget")
        fore = rotor.neck(parts["drum"])
    tools = check_tools(parts, d)
    data = sweep(d, fore, parts["support"])
    clearance = lift_sweep(d, parts)
    contact = next(row for row in reversed(clearance) if min(row[1:]) == 0)
    cases = study()
    files = []

    def save(name, content):
        path = folder / name
        path.write_bytes(content)
        files.append(path)

    summary = [
        "# Three-axis fit study · HOLD powered use",
        "",
        f"Lift axis {P.height:g} mm above pan output. Motor to floor {P.height - 13 - R:g} mm, with a continuous R{P.blend:g} inner bend.",
        f"First sampled local contact down from horizontal at {contact[0]}° ({('lift socket or tube', 'lower strand', 'upper strand')[contact[1:].index(0.0)]}). See lift.csv. This excludes the table.",
        "",
        f"Upper tube end {P.support_seat:g} mm from axle, {P.support_seat - 2 * d.r - P.groove_wall:g} mm from running rim. Open Ø{2 * P.fork_throat:g} mm shoulder, {P.fork_lip:g} mm deep.",
        f"Cheek inner faces at Z = {links.REAR:g} and +{links.FRONT:g} mm. Opening {links.FRONT - links.REAR:g} mm, boss span {P.rim_high - P.rim_low:g} mm.",
        f"Flush shaft {links.FLUSH:g} mm. Stock {AXLE.length:g} mm shaft leaves {links.OVERHANG:g} mm outside each cheek when centered. Same bearings and pinch length.",
        "",
        f"Model Ø{d.cord:g} mm free cord. Matched {d.lead:g} mm pinion lead, strand spacing {2 * d.half * d.lead:.3f} mm at both wheels. Mouths {mouths[0]:.2f}/{mouths[1]:.2f} mm. Pinion crest {d.lead - mouths[0]:.2f} mm.",
        f"Sampled nominal axial exit clearance {gaps[0]:.3f}/{gaps[1]:.3f} mm (pinion/drum). Verify on coupons before assembly.",
        f"Centered open U tracks {2 * d.groove:g} mm wide at pitch and {d.groove + P.groove_wall:g} mm deep. Tangent extensions {360 * d.runout(1):.2f}° at pinion and {360 * d.runout(2):.2f}° at drum.",
        "",
        f"Inner Ø{P.rotor_eye:g} mm eyes with R{P.rotor_bend:g} mm centerline bends and Ø{2 * anchor.KNOT:g} mm trial knots 180° apart. Feed both ends from outside, draw slack out axially and tie before installing the fork. Test on anchor-coupon.stl."
        if optimized
        else f"Two half-open Ø{2 * anchor.SADDLE:g} mm saddles 180° apart. Ø{2 * anchor.KNOT:g} mm stopper models with straight tangent entries. Neutral wrap {360 * d.neutral_wrap:.2f}°. Check fit and retention with anchor-coupon.stl.",
        "",
        f"Tube end setback along tangent {P.fore_seat:g} mm. Distance from axle to end center {np.hypot(d.fore_offset, P.fore_seat):.2f} mm.",
        f"Tube center {d.fore_offset:g} mm below axle when straight. Tube OD offset {d.standoff:g} mm from Ø{4 * d.r + 2 * P.groove_wall:g} running surface. Winding midpoint {ZERO:g}°.",
        f"First nominal cord contact at {data[0][0]:g}° on the rear flat and {data[-1][0]:.3f}° on the {'fold flat' if optimized else 'distal tube edge'}, spanning {data[-1][0] - data[0][0]:.3f}°. Cord contact cannot arrest motion reliably. Hand fit only.",
        "",
        *traction.rows(d),
        "Nominal mm. Two strands at 1° steps. Margins at the moving tangencies exclude the cord radius.",
        "",
        "| Pitch diameters | Pinion edge | Drum edge | Min wrap ° |",
        "|---|---:|---:|---:|",
    ]
    if optimized:
        profile = analysis["profile"]
        edge = d.margins()
        summary[2:2] = [
            f"Reprint both wheels together. Uncompressed Ø{d.cord:g} mm cord leaves {edge[0]:.2f}/{edge[1]:.2f} mm at the pinion/drum edges at tangency, below the old {P.clearance:g} mm trial margin. Check crest continuity, sag inside the bend and tracking on the real line.",
            "",
            f"Drum only · {chosen['grams']:.2f} g estimated, {P.rotor_mass_limit:g} g limit. Use {profile['walls']} walls at {profile['width']:g} mm, {profile['skins']} skins per side at {profile['height']:g} mm and {profile['infill']:.0%} gyroid. Confirm filament mass in the slicer before printing.",
            "",
            f"Split width 2 mm. Root Ø{2 * P.rotor_relief:g} mm centered {P.rotor_split:g} mm behind the tube end. Each R8 bend continues straight for {d.outlet_length:g} mm to an exposed seat. Slide plain M4 nuts from the outer edge toward the forearm tube through the {P.nut_slot_width:g} × {P.nut_slot_height:g} mm slots. Use washers only under the screw heads on −Z. Test nut entry on nut-coupon.stl and knot retention on anchor-coupon.stl before assembly.",
            "",
        ]
    for r in P.radii:
        a, b, c = replace(d, r=r).margins()
        summary.append(f"| {2 * r:g}/{4 * r:g} | {a:.2f} | {b:.2f} | {c:.1f} |")
    summary.extend(
        [
            "",
            f"Selected {2 * d.r:g}/{4 * d.r:g}. {tools} tool and fit interference checks passed.",
            "",
            f"A1 mini · {' × '.join(map(str, P.print_volume))} mm. Each part is checked separately in its fixed print orientation. Centered margins exclude brim, skirt, supports and printer exclusions.",
            "",
            "| Part | Print XYZ mm | XY margin per side mm | Solid cm³ |",
            "|---|---|---|---:|",
        ]
    )
    for name, body in parts.items():
        m = orient(name, body)
        save(name + ".stl", m.export(file_type="stl"))
        mx, my = (P.print_volume[:2] - m.extents[:2]) / 2
        summary.append(
            f"| {name} | {' × '.join(f'{x:.1f}' for x in m.extents)} | {mx:.2f} × {my:.2f} | {m.volume / 1000:.1f} |"
        )
    # Isolate the running band so topology branches cannot leave loose coupon fragments.
    wheel = d.wheel() if optimized else parts["drum"]
    for name in ("pinion", "drum"):
        coupon = groove_coupon(name, wheel if name == "drum" else parts[name], d)
        save(name + "-coupon.stl", coupon.export(file_type="stl"))
    save("anchor-coupon.stl", anchor_coupon(parts["drum"], d).export(file_type="stl"))
    if optimized:
        save("nut-coupon.stl", nut_coupon(parts["drum"], d).export(file_type="stl"))
    alignment = []
    for angle, name in [
        (data[0][0], "flat-contact"),
        (data[-1][0], "fold-contact" if optimized else "tube-contact"),
        (0, "extended"),
        (ZERO, "midpoint"),
        (90, "assembly"),
        (180, "folded"),
        (90, "stock-shaft"),
    ]:
        pose = scene(parts, d, angle, flush=name != "stock-shaft")
        alignment.extend(motor_alignment(pose).values())
        save(name + ".glb", pose.export(file_type="glb"))
    summary.extend(
        [
            "",
            f"Opposing motor faces {P.face_spacing:g} mm apart. Maximum elbow stack, tube and pan alignment error across seven exports {max(map(abs, alignment)):.4f} mm.",
        ]
    )
    (root / "assembly.glb").write_bytes((folder / "assembly.glb").read_bytes())
    labels = LABELS
    with (folder / "sweep.csv").open("w") as out:
        writer = csv.writer(out)
        writer.writerow(labels)
        writer.writerows(data)
    files.append(folder / "sweep.csv")
    with (folder / "lift.csv").open("w") as out:
        writer = csv.writer(out)
        writer.writerow(["lift_deg", "lift_and_tube", "lower_span", "upper_span"])
        writer.writerows(clearance)
    files.append(folder / "lift.csv")
    summary.extend(
        [
            "",
            "Minimum envelope gaps in mm (10 mm search limit, includes intended strand contact at both limits)",
            "",
        ]
    )
    for label, value in zip(labels[1:], np.min(data, axis=0)[1:], strict=True):
        summary.append(f"- {label} {value:.2f}")
    summary.extend(
        [
            "",
            "Lift web coupon. See trio.md for assumptions and limits.",
            "",
            "| End width | Mesh | Max mm | P95 MPa | Peak MPa |",
            "|---:|---:|---:|---:|---:|",
        ]
    )
    for i, c in enumerate(cases):
        if i == 6:
            summary.extend(
                [
                    "",
                    "Tapered cheek clamped at floor. Bend excluded.",
                    "",
                    "| Foot width | Mesh | Max mm | P95 MPa | Peak MPa |",
                    "|---:|---:|---:|---:|---:|",
                ]
            )
        summary.append(
            f"| {2 * c['width']} | {c['h']} | {c['max_vertex_mm']:.5f} | {c['vm_p95_MPa']:.3f} | {c['vm_peak_MPa']:.3f} |"
        )
    if not optimized:
        roots = [socket_cheek(d, wide, h) for wide in (False, True) for h in (4, 2)]
        save("socket.json", json.dumps(roots, indent=2).encode())
        summary.extend(
            [
                "",
                f"One forearm cheek, {P.gravity:g} N lateral load at Y = −65 mm, fixed at pitch.",
                "",
                "| Cheek | Mesh mm | Section mm² | Max mm | P95 MPa | Peak MPa |",
                "|---|---:|---:|---:|---:|---:|",
            ]
        )
        for c in roots:
            summary.append(
                f"| {'Flared' if c['flared'] else 'Previous'} | {c['h']} | {c['area']:.1f} | {c['max_vertex_mm']:.5f} | {c['vm_p95_MPa']:.3f} | {c['vm_peak_MPa']:.3f} |"
            )
    if not optimized:
        seats = [seat(d, thick, h) for thick in (False, True) for h in (1.5, 0.9)]
        save("seat.json", json.dumps(seats, indent=2).encode())
        summary.extend(
            [
                "",
                f"Local knot seat coupon under {seats[0]['load_N'][2]:.2f} N tangent load. See trio.md for exclusions.",
                "",
                "| Section | Mesh mm | Load N | Max mm | P95 MPa | Peak MPa |",
                "|---|---:|---:|---:|---:|---:|",
            ]
        )
        for c in seats:
            summary.append(
                f"| {'Reinforced' if c['reinforced'] else 'Plain'} | {c['h']} | {c['load_N'][2]:.2f} | {c['max_vertex_mm']:.5f} | {c['vm_p95_MPa']:.3f} | {c['vm_peak_MPa']:.3f} |"
            )
    if optimized:
        from . import fork, pareto

        summary.extend(fork.report(analysis["fork"]))
        save("fork.json", json.dumps(analysis["fork"], indent=2).encode())
        summary.extend(rotor.report(analysis))
        summary.extend(pareto.report(analysis))
        save(
            "stiffness.plot.json", json.dumps(pareto.plot(analysis), indent=2).encode()
        )
        save("topology.json", json.dumps(analysis, indent=2).encode())
    else:
        analysis = topology.optimize(d)
        save("topology.json", json.dumps(analysis, indent=2).encode())
        summary.extend(
            [
                "",
                "## Density-optimized drum web",
                "",
                f"{analysis['editable']} editable tetrahedra, {len(analysis['trace']) - 1} density updates. Selected {len(analysis['selected'])} rounded openings on contour trial {len(analysis['trials'])}.",
                f"Minimum 3D gap between the rolled cutters and knot backing is {analysis['land_gap']:.2f} mm.",
                "",
                "Worst ratio of relieved to solid strain energy across 10 cases, limited to "
                + str(P.work_ratio)
                + ". See topology.json for mesh sensitivity and load resultants.",
                "",
            ]
        )
        for result in analysis["results"]:
            summary.append(f"### {result['mesh']} mm mesh target")
            summary.extend(
                [
                    "",
                    "| Web | Worst work ratio | Highest P95 MPa | Peak MPa |",
                    "|---|---:|---:|---:|",
                ]
            )
            for key in ("solid", "previous", "relieved"):
                cases_by_name = result[key]
                ratio = max(
                    case["work_Nmm"] / result["solid"][name]["work_Nmm"]
                    for name, case in cases_by_name.items()
                )
                summary.append(
                    f"| {key} | {ratio:.3f} | {max(c['vm_p95_MPa'] for c in cases_by_name.values()):.3f} | {max(c['vm_peak_MPa'] for c in cases_by_name.values()):.3f} |"
                )
            summary.append("")
    save("stress.json", json.dumps(cases, indent=2).encode())
    save("report.md", ("\n".join(summary) + "\n").encode())
    with ZipFile(folder / "trio.zip", "w", ZIP_DEFLATED) as archive:
        for path in files:
            archive.write(path, path.name)
        archive.write("hardware/trio.md", "trio.md")
    print(folder / "trio.zip")


if __name__ == "__main__":
    build(Path("build"))
