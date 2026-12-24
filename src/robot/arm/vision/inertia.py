"""Rigid load increments about the arm's six joint axes at a common pose."""

import numpy as np

from robot.arm import catalog, parts, tripod
from robot.arm.split import check

JOINTS = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "forearm_roll",
    "wrist_flex",
    "wrist_deviation",
)


def moments(hinges, frames, loads):
    """Add world-space (link, kg, centre, centroidal tensor) loads up the tree."""
    parent = {h.child: h for h in hinges}
    result = dict.fromkeys(JOINTS, 0.0)
    for link, mass, center, inertia in loads:
        while link in parent:
            h = parent[link]
            link = h.parent
            if h.name in result:
                at, rotation = frames[link]
                axis = rotation.apply(h.axis)
                offset = center - (at + rotation.apply(h.at))
                radius = np.cross(axis, offset)
                result[h.name] += mass * (radius @ radius) + axis @ inertia @ axis
    return np.array(list(result.values()))


def rigid(bodies, frames):
    for link, group in bodies.items():
        mass, center, tensor = parts.mass_properties(group)
        at, rotation = frames[link]
        r = rotation.as_matrix()
        yield link, mass, at + rotation.apply(center), r @ tensor @ r.T


def supported(loom, frames, indices):
    """Illustrative only. Allocate each free span equally to its anchors."""
    density = catalog.load().cameras.lead_mass / loom.study.v.lead_length
    for i in indices:
        first = "hand" if i < 2 else "forearm"
        links = (first, "forearm", "elbow_hub", "upper_arm")
        anchors = loom.anchors(frames, i)
        lengths = np.zeros(4)
        lengths[:-1] += loom.budget[i] / 2
        lengths[1:] += loom.budget[i] / 2
        if i < 2:
            lengths[0] += loom.straight
        for link, point, length in zip(links, anchors, lengths, strict=True):
            yield link, density * length, point, np.zeros((3, 3))


def comparison(arm, **angles):
    bare, _ = tripod.assembly(arm, cameras=False)
    fitted, hinges = tripod.assembly(arm)
    frames = check.frames(arm, hinges, **angles)
    before = moments(hinges, frames, rigid(bare, frames))
    changes = {}
    for link in ("hand", "forearm"):
        loads = list(rigid({link: fitted[link]}, frames))
        original = list(rigid({link: bare[link]}, frames))
        mass = loads[0][1] - original[0][1]
        delta = moments(hinges, frames, loads) - moments(hinges, frames, original)
        changes[link] = mass, delta
    return before, changes


def report(arm, loom=None):
    before, changes = comparison(arm)
    hand, fore = changes["hand"], changes["forearm"]
    delta = hand[1] + fore[1]
    c = catalog.load().cameras
    yield "## Camera inertia"
    yield f"""
Horizontal extension, neutral wrist, empty closed pinch. Each row locks the other
joints and the bank relative to its parent. Rigid bodies only, no motor reflection.
Hand +{hand[0] * 1000:.2f} g, forearm +{fore[0] * 1000:.2f} g, total +{(hand[0] + fore[0]) * 1000:.2f} g.
Includes two {c.module_mass * 1000:g} g boards with lenses, an assumed {c.depth_mass * 1000:g} g A010,
solid PETG, {c.tube_od * 1000:g}/{c.tube_id * 1000:g} mm carbon tubes, pads, clamps,
ear fasteners and extra screw grip. Flexible leads excluded.

| Joint (kg m²) | Bare Split | Hand Δ | Forearm Δ | Total Δ | Fitted | Increase |
|---|---:|---:|---:|---:|---:|---:|"""
    for i, name in enumerate(JOINTS):
        yield f"| {name} | {before[i]:.8f} | {hand[1][i]:.8f} | {fore[1][i]:.8f} | {delta[i]:.8f} | {before[i] + delta[i]:.8f} | {delta[i] / before[i]:.1%} |"
    if loom is None:
        return
    hinges = loom.study.hinges
    frames = check.frames(arm, hinges)
    uvc = list(supported(loom, frames, (0, 1)))
    depth = list(supported(loom, frames, (2,)))
    rate = 1000 * c.lead_mass / arm.vision.lead_length
    yield f"""
Each free USB span shares its mass between its two supports. The straight
UVC exits ride on the hand. At {rate:g} g/m through the upper tie this adds
{sum(p[1] for p in uvc) * 1000:.2f} g for both UVC leads and {sum(p[1] for p in depth) * 1000:.2f} g
if the depth lead has the same linear density. These are point-load estimates.
The run beyond the upper tie, plug weight distribution, cable drag and
elasticity are unknown. Only the rigid column is installed in Newton.

| Joint (kg m²) | Rigid Δ | Two UVC leads Δ | Depth lead Δ | Combined Δ |
|---|---:|---:|---:|---:|"""
    a = moments(hinges, frames, uvc)
    b = moments(hinges, frames, depth)
    for i, name in enumerate(JOINTS):
        yield f"| {name} | {delta[i]:.8f} | {a[i]:.8f} | {b[i]:.8f} | {delta[i] + a[i] + b[i]:.8f} |"
