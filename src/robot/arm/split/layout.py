"""Installed dimensions shared by the prototype geometry and its screens."""

import math
from dataclasses import replace

from robot.arm.spec import SpecError


def winding(arm):
    """Pinion angle remaining in degrees and strand tension change in N."""
    s = arm.split
    roll = arm.joints[arm.index["forearm_roll"]]
    if roll.ratio != 2 or s.pinion <= 0 or s.roll_limit <= 0:
        raise SpecError("expected a positive 2:1 roll drive")
    twist = s.roll_limit / (arm.arm.series_stiffness * roll.ratio**2)
    wind = max(map(abs, roll.range)) + math.degrees(twist)
    half = s.roll_limit / (2 * s.pinion * roll.ratio * arm.arm.roll_efficiency)
    return 180 - wind * roll.ratio, half


def configure(arm):
    s = arm.split
    lo, hi = s.command
    if hi - lo < 180 or not s.range[0] < lo < hi < s.range[1]:
        raise SpecError("need 180 degrees between the padded stops")
    if not (s.guide[0] < s.guide[1] < hi and s.lift - hi >= arm.drive.crank_min):
        raise SpecError("fold conflicts with guide or absolute forearm limit")
    if not 0 < s.travel < s.spring_size[2] - s.preload or s.spring <= 0:
        raise SpecError("invalid carriage travel")
    if s.centres <= 3 * s.pinion or s.lane * 2 <= arm.tendon.line:
        raise SpecError("roll wheels or line lanes overlap")
    reserve, half = winding(arm)
    if not 0 < s.reserve <= reserve or half >= arm.compact.pretension:
        raise SpecError("insufficient roll wrap or strand pretension at torque limit")
    link = arm.links["elbow_hub"]
    return replace(
        arm,
        split=replace(s, enabled=True),
        links=arm.links | {"elbow_hub": replace(link, end=(0, 0, s.height))},
        joints=tuple(
            replace(j, range=s.range) if j.name == "elbow_flex" else j
            for j in arm.joints
        ),
        bank=replace(arm.bank, pull=s.pull, setback=s.rear, exit_radius=s.inlet),
        wide_wrist=replace(
            arm.wide_wrist,
            housing=s.housing,
            loop_clock=s.clock,
            loop_bias=s.bias,
            top=s.top,
            bar_span=s.bars,
        ),
        stops=replace(arm.stops, hand_guide=s.guide),
    )


def guide(arm, lift, fold):
    """Degrees. Enter the last part of the fold only at the study elevation."""
    s = arm.split
    low, high = s.guide
    fold = min(fold, lift - arm.drive.crank_min)
    if not math.isclose(lift, s.lift, abs_tol=0.5):
        fold = min(low, fold)
    return fold, min(1, max(0, (fold - low) / (high - low)))
