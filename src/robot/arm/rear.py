"""Rear servo CAD study. No cut order, control limits or spring sizing."""

import math
from dataclasses import replace
from pathlib import Path

from robot.arm import cad, catalog, clearance, hubs, parts
from robot.arm.spec import Arm


def layout(arm: Arm, *, above: bool = False) -> Arm:
    """Use parallel as the CAD travel limit while the mechanical stops are absent."""
    r = arm.rear
    arm = replace(
        arm,
        arm=replace(arm.arm, elbow_stops=False, roll_above=above),
        rear=replace(r, active=True),
        bank=replace(arm.bank, enabled=False),
    )
    frame = hubs.layout(arm)
    upper = arm.links["upper_arm"]
    link = arm.links["forearm"]
    hub = arm.links["elbow_hub"]
    motors = tuple(replace(p, at=(r.station, *p.at[1:])) for p in r.mockups)
    # Enclose disk edges at every roll in the existing swept-case screen.
    length, width, _ = catalog.load().motors["sts3215"].body
    face = math.hypot(*motors[0].at[1:])
    disk = math.hypot(face + r.drum_width, r.drum_radius)
    extra = max(
        disk - math.hypot(face, width / 2),
        r.drum_radius - catalog.load().roll.servo_offset,
    )
    if r.tail < -r.station + length / 2:
        raise ValueError("tube ends before rear servo cases")
    return replace(
        arm,
        arm=replace(
            arm.arm, socket=-r.tail, roll_tie=r.tie, roll_tab=r.tab, servo_reserve=extra
        ),
        stops=replace(arm.stops, hand_guide=r.guide),
        links=arm.links
        | {
            "upper_arm": replace(
                upper,
                end=(r.span, 0, 0),
                hubs=tuple(
                    replace(hub, x=r.span) if hub.kind == "elbow" else hub
                    for hub in upper.hubs
                ),
                cut=r.span - frame.shoulder.start - frame.elbow_clamp.start,
            ),
            "elbow_hub": replace(hub, end=(0, 0, r.offset)),
            "forearm": replace(
                link, cut=link.length - arm.arm.bracket + r.tail, parts=motors
            ),
        },
        joints=tuple(replace(j, range=(15, 180)) if j.drive else j for j in arm.joints),
    )


def fold_gap(arm: Arm, fold: float) -> float:
    """Minimum guided clearance in mm at one fold over the permitted lift range."""
    joints = tuple(replace(j, range=(fold, fold)) if j.drive else j for j in arm.joints)
    return min(clearance.folded_gaps(replace(arm, joints=joints), step=0.1).values())


def write(base: Arm, path: Path) -> None:
    """Generate the compact variant only, with no production BOM or DXFs."""
    arm = layout(base)
    gaps = clearance.sweep(arm)
    for candidate in (layout(base, above=True), arm):
        bodies, _ = parts.assembly(candidate, closed=True, mounted=True)
        fork = bodies["elbow_hub"]
        mass = sum(s.mass for s in fork)
        ears = sum(s.mass for s in fork if s.name in ("fork_fork+", "fork_fork-"))
        top = max(
            s.at[2] + (s.size[2] / 2 if s.shape == "box" else s.size[0]) for s in fork
        )
        side = "above" if candidate.arm.roll_above else "inside"
        local = clearance.sweep(candidate) if candidate.arm.roll_above else gaps
        print(
            f"Roll servo {side}: fork {mass * 1000:.1f} g, ears {ears * 1000:.1f} g, "
            f"top {top * 1000:.1f} mm, drive to arm {local['core to upper arm']:.2f} mm"
        )
    gaps |= (
        clearance.folded_gaps(arm)
        | clearance.roll_balance_gaps(arm)
        | clearance.balance_gaps(arm)
    )
    for pair in (
        "fork sleeve to core",
        "rod to forearm",
        "hand to deck",
        "return_axle",
    ):
        print(f"{pair}: {gaps[pair]:.2f} mm")
    if min(gaps.values()) <= 0:
        raise ValueError(f"Review clearance at {min(gaps, key=gaps.get)}")
    for q in (180, 180.4, 180.5, 181):
        print(f"Fold {q:g}°: {fold_gap(arm, q):.2f} mm guided envelope gap")
    expect = cad.write(arm, path)
    print(f"{path}: {expect['bodies']} bodies. Packaging only, no elbow stops.")
