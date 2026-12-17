"""Compile one symmetric bank from an ordered list of pitch diameters."""

import argparse
import csv
import math
from dataclasses import replace
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np

from robot.arm import spec, tripod
from robot.arm.bank import base, check, export, frame, inertia
from robot.arm.bank.pocket import SLEEVE


def rail_flex(l, span, force, moment):
    """Cantilever deflection at the slide centre, ideal tube, mm and N."""
    od, bore = (d * 1000 for d in l.arm.drive.rod)
    rigidity = 69000 * math.pi * (od**4 - bore**4) / 64
    bending = np.array([moment[1], -moment[0]])
    return np.linalg.norm(force[:2] * span**3 / 3 + bending * span**2 / 2) / rigidity


def calibration(l):
    motor = l.arm.motors["sts3215"]
    row = {
        "pitch_mm": 2 * l.radius,
        "turns": l.turns,
        "walk_mm": l.walk,
        "mm_per_count": math.tau * l.radius / 4096,
        "rated_N": motor.continuous * 1000 / l.radius,
        "unloaded_mm_s": motor.speed * l.radius,
    }
    for state, travel in (("relaxed", 0), ("loaded", l.stroke)):
        for edge, turns in (("start", 0), ("middle", l.turns / 2), ("end", l.turns)):
            fleet, approach = l.approach(travel, turns)
            row[f"{state}_{edge}_fleet_deg"] = fleet
            row[f"{state}_{edge}_idler_deg"] = approach
            start, touch, *_ = l.contacts(travel, turns)
            force = np.subtract(touch, start)
            force /= np.linalg.norm(force)
            centre = (l.u, l.v, l.slider(travel) + SLEEVE / 2)
            arm_mm = np.subtract(start, centre)
            prefix = f"{state}_{edge}_"
            row[prefix + "axial_fraction"] = -force[2]
            row[prefix + "inclination_deg"] = math.degrees(math.acos(-force[2]))
            row[prefix + "side_at_60N"] = 60 * math.hypot(*force[:2])
            moment = np.cross(arm_mm, force * 60)
            row[prefix + "moment_at_60N_Nm"] = np.linalg.norm(moment) / 1000
            if l.parallel:
                for name, root in (
                    ("seat", l.slider(l.stroke)),
                    ("base", l.rail_ends[0]),
                ):
                    row[prefix + name + "_flex_mm"] = rail_flex(
                        l, centre[2] - root, force * 60, moment
                    )
    return row


def generate(arm, root, diameters: list[float] | None = None):
    # This standalone sweep compares sliding cartridges, including non-six counts.
    arm = replace(arm, bank=replace(arm.bank, fixed_servos=False))
    if diameters is not None:
        arm = replace(
            arm, bank=replace(arm.bank, pitches=tuple(d / 1000 for d in diameters))
        )
    selected, trials = arm.bank_model.fit
    l = selected.layout
    b = l.bank
    fixed = arm.bank_model.fixed
    removal = check.removal(l, fixed)
    if l.parallel:
        tool_gap = check.access(l, fixed)
        bore_length = check.passage(arm)
    for d in sorted({*b.pitch_range, *b.pitches}):
        layout = replace(l, pitch=d)
        try:
            check.check_solids(layout, fixed)
            check.check_groove(layout)
        except spec.SpecError as exc:
            raise spec.SpecError(f"{d * 1000:g} mm drum: {exc}") from exc
    clear = check.installation(l)
    folder = root / (
        f"{b.count}x-" + "-".join(export.pitch_label(p) for p in b.pitches)
    )
    folder.mkdir(parents=True, exist_ok=True)
    files = export.views(folder, arm.bank_model)
    compare = folder / "angles.csv"
    with compare.open("w", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(
            [
                "output_end",
                "roll_deg",
                "tilt_deg",
                "origin_mm",
                "limiting_screen",
                "margin_mm",
            ]
        )
        for trial in trials:
            m = trial.layout
            writer.writerow(
                [
                    "front" if m.forward else "rear",
                    trial.roll,
                    m.angle,
                    m.origin,
                    trial.worst,
                    round(trial.gap, 3),
                ]
            )
    channels = folder / "channels.csv"
    rows = [
        {
            "station": i + 1,
            "azimuth_deg": i * l.step,
            "function": tripod.CHANNELS[i] if b.count == 6 else "",
            **calibration(l.channel(i)),
        }
        for i in range(b.count)
    ]
    with channels.open("w", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    summary = folder / "fit.md"
    force = l.spring.rate * (b.stroke + b.preload_travel)
    rail = l.rail_ends[1] - l.rail_ends[0]

    def limits(field):
        values = [v for row in rows for k, v in row.items() if k.endswith(field)]
        return f"{min(values):.2f}–{max(values):.2f}"

    support = (
        "individually tied rails, external lead loops, no upper ring"
        if l.parallel
        else f"rear retainer Ø{2 * l.retainer_radius:g} mm"
    )
    lines = [
        f"# {b.count} actuators at {l.step:g}° spacing",
        f"Ø{1000 * b.diameter:g} × {1000 * b.length:g} mm clearance envelope. Base face {b.setback * 1000:g} mm behind the elbow.",
        f"{'Sensor board' if l.parallel else 'Front plate'} Ø{frame.nose_radius(l) * 2:g} mm, {support}.",
        f"Output end {'forward' if l.forward else 'rearward'}, rail tilt {l.angle:g}°, nominal rail length {rail:.2f} mm.",
        f"Allow {b.pull * 1000:g} mm pull plus {l.stroke:g} mm spring stroke. Common spool width {l.width:.2f} mm.",
        f"Trial only, {b.count} × Lee Spring {l.spring.part}. Spring at stops {l.spring.rate * b.preload_travel:.1f}–{force:.1f} N.",
        f"Sampled line inclination to rail {limits('inclination_deg')}°. At 60 N tension, side load {limits('side_at_60N')} N and moment about the sleeve midpoint {limits('moment_at_60N_Nm')} N·m.",
        *(
            [
                f"Rail-only cantilever estimate at 60 N, no upper support. Ideal clamp at spring seat tip {limits('seat_flex_mm')} mm, at tube base {limits('base_flex_mm')} mm. Verify the actual joint and guide under load."
            ]
            if l.parallel
            else []
        ),
        "For ideal static tension divide the spring force by axial_fraction in channels.csv. Check friction and preload on the bench.",
        f"PCB service clearance off the arm ≥ {math.floor(removal * 100) / 100:.2f} mm with leads clear.",
        "",
        *(
            [
                "Station order for the three-finger wrist and hand",
                ", ".join(tripod.CHANNELS),
                "",
            ]
            if b.count == 6
            else []
        ),
        "| Station | Pitch mm | Turns | Rated N | Unloaded mm/s | Peak fleet ° | Peak idler ° |",
        "|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for row in rows:
        fleet = max(abs(v) for k, v in row.items() if k.endswith("fleet_deg"))
        idler = max(abs(v) for k, v in row.items() if k.endswith("idler_deg"))
        lines.append(
            f"| {row['station']} | {row['pitch_mm']:g} | {row['turns']:.3f} | {row['rated_N']:.1f} | {row['unloaded_mm_s']:.1f} | {fleet:.2f} | {idler:.2f} |"
        )
    lines += [
        "",
        "Ideal force and speed are separate limits. See channels.csv for signed angles.",
        "",
        "## Best envelope clearance by cartridge rotation",
        "",
    ]
    for roll in sorted({t.roll for t in trials}):
        t = max(
            (trial for trial in trials if trial.roll == roll),
            key=lambda trial: trial.gap,
        )
        lines.append(
            f"- {roll}° at {t.layout.angle:g}° tilt, {t.gap:.2f} mm ({t.worst})"
        )
    lines += [
        "",
        "## Selected pack screens in mm",
        "",
        *[f"- {name} {v:.2f}" for name, v in selected.margins.items()],
        "",
        "## Trial fasteners, verify fit before purchase",
        "",
        f"- {2 * b.count} M3 × 12 keeper, {2 * b.count} M3 × {l.foot_screw if l.parallel else 8:g} idler feet, {b.count} M3 × {6 if l.parallel else 8} board",
        f"- {b.count} M4 × {l.tie_length:g} through ties with wide stop washers, stock spacers and nylon-insert locknuts"
        if l.parallel
        else f"- {b.count} M4 rail ties cut to {l.tie_seats[1] - l.tie_seats[0] + 4.6:.2f} mm under head with standard nuts",
        "- Printed split tube adapter and stainless band HOLD"
        if l.parallel
        else f"- {b.count} M4 × 10 nose to flange, four M4 × 50 flange to hub",
        "",
        "## Existing arm separation screens in mm",
        "",
        *[f"- {name} {v:.2f}" for name, v in clear.items()],
        "",
        *(
            [
                f"Ø34 mm gauge clear over {bore_length * 1000:g} mm from outlet to wrist entrance at all roll angles.",
                f"Minimum off-arm tool gap {tool_gap:.2f} mm using a Ø{b.mount.nut_tool * 1000:g} socket and head-width drivers.",
                "",
                *base.fabrication(l),
                "",
                *base.report(l),
            ]
            if l.parallel
            else [
                "Inclined study only. Legacy flange and shaft obstruct the tendon path.",
                "",
            ]
        ),
        *inertia.report(arm.bank_model),
        "",
        "See bank.md before printing. Negative margins block installation.",
    ]
    summary.write_text("\n".join(lines) + "\n")
    path = folder / "bank.zip"
    with ZipFile(path, "w", ZIP_DEFLATED) as z:
        for item in [*files, compare, channels, summary, Path("hardware/bank.md")]:
            z.write(item, item.name)
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "diameters",
        type=float,
        nargs="*",
        help="one drum pitch diameter in mm per channel in angular order",
    )
    args = parser.parse_args()
    try:
        print(generate(spec.load(), Path("build/bank"), args.diameters or None))
    except spec.SpecError as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
