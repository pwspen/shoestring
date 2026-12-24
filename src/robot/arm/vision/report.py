"""Reproducible optical and mechanical comparisons. All drawing dimensions in mm."""

import numpy as np

from robot.arm import catalog
from robot.arm.spec import SpecError
from robot.arm.vision import bench, inertia, sight
from robot.arm.vision.model import Pose
from robot.arm.vision.mounts import X


def mm(vector):
    return " / ".join(f"{x * 1000:z.1f}" for x in vector)


def optics(study):
    v = study.v
    yield "## UVC pair"
    yield f"""
Each lens points at the closed pinch, hand XYZ {mm(study.pinch)}. Both axes
turn {v.yaw:g}° together about Z through the pinch. Positions use barrel fronts.
The two fixed printed ends are sized for the selected focus. Other settings
are optical comparisons and require new prints and new mechanical checks.

Cells count clear rays out of 81 shared by both views on a {v.patch * 1000:g} mm square.
Opening is fraction of root travel from pinch. Approach moves the square
{v.approach * 1000:g} mm forward. Cone is the full circular field needed for all samples
at pinch / approach, independent of occlusion. Confirm actual focus and field.

| Focus | Upper eye XYZ | Baseline | 100% | 50% | 10% | Pinch | Approach 50% | Cone ° |
|---:|---|---:|---:|---:|---:|---:|---:|---:|"""
    for distance in v.focus:
        top, bottom = study.pair(distance)
        base = np.linalg.norm(top.eye - bottom.eye)
        results = [
            sight.stereo(study, distance, Pose(opening=o)) for o in (1, 0.5, 0.1, 0)
        ]
        approach, cone = sight.stereo(study, distance, Pose(opening=0.5), v.approach)
        counts = " | ".join(str(n) for n, _ in results)
        yield f"| {distance * 1000:g} | {mm(top.eye)} | {base * 1000:.1f} | {counts} | {approach} | {results[0][1]:.1f} / {cone:.1f} |"
    yield """
## A010

Shaft frame at elbow X. Clock from +Z towards +Y. Aim at the straight approach
point. Half-open hand, in-range clear rays out of 81. Pitch columns follow the
approach patch with the hand. No lens crop. Gap columns screen a fixed radial
post and a rolling return boom against six spans at 39 roll samples with bank
locked. A zero means contact. The spans are numbered from the upper wrist line.
Flat checks both printed bases against a single assembly plane.

| X / radius / clock ° | Pinch range | Pinch | Approach | −40° | +40° | Post gap / line | Boom gap | Flat |
|---|---:|---:|---:|---:|---:|---|---:|---|"""
    for station in v.stations:
        m = study.depth(station)
        try:
            bench.on_table(m)
            flat = "yes"
        except SpecError:
            flat = "no"
        gap, rolling = sight.post_gaps(study, station, m)
        d = np.linalg.norm(study.pinch + study.arm.links["forearm"].length * X - m.eye)
        counts = " | ".join(
            str(sight.depth_view(study, m, Pose(pitch=p, opening=0.5), advance)[0])
            for p, advance in (
                (0, 0),
                (0, v.approach),
                (-40, v.approach),
                (40, v.approach),
            )
        )
        yield f"| {mm(station[:2])} / {station[2]:g} | {d * 1000:.1f} | {counts} | {gap[0] * 1000:.2f} {gap[3]} | {rolling[0] * 1000:.2f} | {flat} |"


def harness(loom):
    v = loom.study.v
    c = catalog.load().cameras
    yield f"""
## USB relief

Each section has its own fixed length, longest sampled chord plus {v.loop_extra * 1000:g}.
Cells give shortest chord / longest chord / allocated length. Wrist includes
the UVC straight exit. Depth shares the rolling guide. Last tie on the upper arm
ends the model. Unknown bend limits, jacket stiffness, twist and support reactions.

| Lead | Wrist | Roll | Elbow | Total to upper tie |
|---|---|---|---|---:|"""
    straight = np.zeros_like(loom.budget)
    straight[:2, 0] = loom.straight
    lengths = loom.budget + straight
    for i, name in enumerate(("Top", "Bottom", "A010")):
        values = np.stack([loom.low, loom.high, loom.budget])[:, i] + straight[i]
        yield (
            f"| {name} | "
            + " | ".join(mm(col) for col in values.T)
            + f" | {lengths[i].sum() * 1000:.1f} |"
        )
    yield f"""
Illustrative supported mass per UVC cable in grams. Assume uniform
{c.lead_mass * 1000:g} g over {v.lead_length * 1000:g} mm including ends. Each PCB adds
{c.module_mass * 1000:g} g. Split support assigns half the wrist loop to the hand.
Full section assigns all cable up to the named tie. The last column assumes the
whole lead hangs on the hand. Reweigh actual sections before balancing.

| Lead | Split support | Guide tie | Elbow tie | No support |
|---|---:|---:|---:|---:|"""
    for i, name in enumerate(("Top", "Bottom")):
        mass = c.lead_mass * 1000
        scale = mass / v.lead_length
        split = (straight[i, 0] + loom.budget[i, 0] / 2) * scale
        yield f"| {name} | {split:.2f} | {lengths[i, 0] * scale:.2f} | {lengths[i, :2].sum() * scale:.2f} | {mass:g} |"


def report(study, poses, loom, results):
    v = study.v
    yield "# Split camera trial · HOLD fabrication and powered motion"
    yield f"""
All dimensions in mm. Start at {v.working * 1000:g} focus, lens XYZ in the hand frame
{mm(loom.cams[0].eye)} and {mm(loom.cams[1].eye)}. A010 window XYZ in the rolling
shaft frame {mm(loom.cams[2].eye)}. See hardware/vision.md for assumptions.
"""
    yield from bench.report(loom)
    yield from optics(study)
    yield from harness(loom)
    yield from inertia.report(study.arm, loom)
    yield f"""
## Interference at the selected setting

{len(poses)} discrete poses. Clearances capped at 10 mm. The closest pair
identifies one limiting pose. Zero indicates contact or overlap.

| Check | Gap | Pair | Pose | Contacts |
|---|---:|---|---|---:|"""
    for name, rows in results.items():
        gap, k, l, pose = min(rows)
        pair = f"{k} / {l}" if k else "—"
        contacts = sum(row[0] < 1e-7 for row in rows)
        yield f"| {name} | {gap * 1000:.2f} | {pair} | {pose if k else '—'} | {contacts} |"
    for name, rows in results.items():
        for gap, k, l, pose in rows:
            if gap < 1e-7:
                yield f"\n- {name}, {pose} — {k} touches {l}."
