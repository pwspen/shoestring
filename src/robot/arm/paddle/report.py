"""Study readout. Dimensions in millimetres and angles in degrees."""

from dataclasses import replace
from math import degrees, radians

import numpy as np

from robot.arm.paddle import drive
from robot.arm.paddle.model import Pose, Study
from robot.arm.paddle.screen import Screen


def values(nums, scale=1):
    return " / ".join(f"{v * scale:.2f}" for v in nums)


def sizes(screen):
    s = screen.s
    yield "## Advance from installed pins"
    yield ""
    yield "Each row keeps the straight bend station. Minimum gaps in mm from spread to fist, sampled at ≤1° per bend. Inlets include the re-aimed straight lines and swept disconnects."
    yield ""
    yield "| Advance | First segment | Open span | Finger gap | Opposite root | Frame or palm | Min inlet | Free bend at parallel roots |"
    yield "|---:|---:|---:|---:|---:|---:|---:|---:|"
    for d in sorted({*s.p.sweep, s.p.advance, s.p.compare}):
        trial = (
            screen
            if d == s.p.advance
            else Screen(Study(replace(s.arm, paddle=replace(s.p, advance=d))))
        )
        a = trial.s
        sizes = [d, a.first, a.span(), *trial.sweep(a.spread), min(trial.inlets())]
        yield (
            "| "
            + " | ".join(f"{v * 1000:.2f}" for v in sizes)
            + f" | {degrees(drive.free_bend(a, 0)):.1f}° |"
        )


def report(screen):
    s = screen.s
    p = s.p
    poses = s.poses()
    yield "# Two paddles · HOLD"
    yield ""
    yield f"Pins {s.pin * 1000:.1f} mm from wrist, {(s.pin - s.face) * 1000:.1f} from tool face. Pinch contact at X {s.tip(poses['pinch'])[0] * 1000:.2f} mm. Open span tracks the pinch material points."
    yield "Eight modeled pieces per hand. The dowel is a prop. See hardware/paddle.md for the omitted routing hardware and fit limits."
    yield ""
    yield from sizes(screen)
    yield ""
    yield "## Motion"
    yield ""
    yield (
        "Lower bounds on sampled opposite-root and frame/palm gaps on approach to pinch, spread and wrap (mm) "
        + values(screen.approach(), 1000)
        + "."
    )
    yield "The pinch and seam touch intentionally. All exported poses checked for positive-volume intersections before meshing."
    yield ""
    yield "Minimum finger / opposite-root / frame or palm gaps (mm)"
    yield ""
    old = screen.clearances(Pose(s.lo, s.limit, s.spread))
    yield "- Old fist angles on these roots " + values(old, 1000)
    yield "- Closing with old splay " + values(screen.sweep(radians(s.f.splay)), 1000)
    yield "- Free bend followed by a root stop " + values(screen.stopped(), 1000)
    yield ""
    extra, shift = screen.blocked(s.spread, routed=False)
    yield f"With spread, geometry alone permits {degrees(extra):.1f}° extra tip bend ({shift * 1000:.1f} mm) in the blocked trial. The exported pose also respects the inside cord bend limit."
    yield ""
    for spread in (0, s.spread):
        turn, shift = screen.blocked(spread)
        yield f"With {degrees(spread):.0f}° spread per side, hold the thumb, common hinge and first branch at pinch angles. Second branch gets {degrees(turn):.1f}° further bend and {shift * 1000:.1f} mm tip-centre displacement before collision or the angle and cord limits."
        yield ""
    yield "## Transmission estimates"
    yield ""
    yield "Line order is thumb / pair / splay. Strain order is return / tip / lateral. Tensions assume stops or contact take excess torque. No load or initial bias."
    yield ""
    yield "| Pose | Opening ° | Tip ° | Spread ° | Pull mm | Tool N | Strain % |"
    yield "|---|---:|---:|---:|---|---|---|"
    for name, q in poses.items():
        bends = f"{degrees(q.bend):.1f}"
        if q.other is not None:
            bends += f" / {degrees(q.other):.1f}"
        yield f"| {name} | {degrees(q.opening):.1f} | {bends} | {degrees(q.spread):.1f} | {values(drive.motion(s, q), 1000)} | {values(drive.forces(s, q))} | {values(drive.strains(s, q), 100)} |"
    yield ""
    loss, floor, limits = drive.upstream(s.arm)
    available = np.array(s.f.link_open) - s.arm.tripod.link_length / 2
    yield "Straight inlet gaps (mm) " + values(screen.inlets(), 1000) + "."
    yield (
        "Disconnect travel remaining at fist (mm) "
        + values(available - drive.motion(s, s.fist), 1000)
        + "."
    )
    yield f"Tip bend when the root reaches its inward stop is estimated at {degrees(drive.free_bend(s, s.fist.opening)):.1f}°."
    yield ""
    yield f"Using installed housing losses only, continuous limits (N) are {values(limits)}. The {floor:.1f} N sensing floor exceeds the zero return at rest."
    for name in ("fist", "blocked"):
        q = poses[name]
        yield f"- {name} winding (N) {values(loss * drive.forces(s, q))}. Inside bend radius of tip line {1000 * (p.flex[0] / (q.other or q.bend) - p.lever[0]):.2f} mm against {1000 * s.arm.tripod.cord_bend:.2f} mm minimum."
    yield ""
    yield "## Catch target"
    yield ""
    room = p.cup[0] - p.membrane / 2 - s.face - s.f.plate
    energy = p.catch_mass * p.catch_speed**2 / 2
    yield f"At centre, {room * 1000:.1f} mm to plate, leaving {(room - p.sag) * 1000:.1f} mm after {p.sag * 1000:.1f} mm sag. A {p.catch_mass * 1000:.0f} g mass at {p.catch_speed:.1f} m/s carries {energy * 1000:.1f} mJ and needs {energy / p.sag:.2f} N mean braking force over that sag, before gravity. No force curve, peak or rebound prediction."
