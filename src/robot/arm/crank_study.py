"""Sizing experiments for the rear crank. No changes to production geometry."""

import math
from dataclasses import dataclass, replace

import numpy as np

from robot.arm import balance, clearance, metrics, parts, spec, workspace


@dataclass
class Trial:
    range_nm: tuple[float, float]
    eye_gap_mm: float
    peak_n: float
    peak_screw_nm: float
    areas: tuple[float, float, float] | None
    median_force: float | None


def variants(arm: spec.Arm):
    """Relative perturbations of the current design, keeping the slide travel."""
    yield "Current", arm
    g, b = arm.arm, arm.balance
    larger = replace(g, anchor=g.anchor * 1.25)
    yield "Longer eye", replace(arm, arm=larger)
    yield (
        "Longer + rephased",
        replace(arm, arm=replace(larger, anchor_angle=g.anchor_angle * 2 / 3)),
    )
    yield (
        "Stiffer",
        replace(
            arm, balance=replace(b, crank=replace(b.crank, rate=b.crank.rate * 1.5))
        ),
    )

    # Longer cable uses 95% of the shortest extension at the low stop.
    # Minimum run occurs directly above the pivot on the eye orbit.
    slide = balance.slides(arm)[1]
    shortest = slide.pull(math.pi / 2 - slide.phase, slide.limits[0]).length
    cable = b.crank.cable + 0.95 * (shortest - b.crank.free)
    crank = replace(b.crank, rate=b.crank.rate * 3, cable=cable)
    sprung = replace(arm, balance=replace(b, crank=crank))
    yield "Stiffer + longer cable", sprung
    yield (
        "Cable + rephased",
        replace(sprung, arm=replace(g, anchor_angle=g.anchor_angle / 2)),
    )


def trial(arm: spec.Arm, studies: dict[str, workspace.Study] | None = None) -> Trial:
    """Measure drive loads through mechanical travel and reject rod overlaps."""
    slide = balance.slides(arm)[1]
    gap = clearance.balance_gaps(arm)["crank eye to A rod"]
    top = (
        arm.joints[arm.index["shoulder_lift"]].range[1]
        - arm.joints[arm.index["elbow_flex"]].range[0]
    )
    angles = np.radians(np.arange(arm.drive.crank_min, top + 1))
    heights = np.linspace(
        *slide.limits, math.ceil((slide.limits[1] - slide.limits[0]) / 0.002) + 1
    )
    peak_n = peak_screw = 0.0
    for angle in angles:
        for height in heights:
            pull = slide.pull(angle, height)
            peak_n = max(peak_n, pull.tension)
            peak_screw = max(peak_screw, abs(pull.screw_torque))
    span = workspace.travel(slide, 0)
    if gap <= 0:
        return Trial(span, gap, peak_n, peak_screw, None, None)
    model = metrics.Assembly(arm)
    if studies is None:
        studies = workspace.study(model)
    neutral = studies["Neutral"]
    downward = studies["Downward"]
    # Repeat the downward 2 kg task with 10% of each rated budget reserved.
    mask, pose = workspace.samples(model, downward.mask.grid, True)
    limits = np.array([parts.torque_limits(arm, j)[0] for j in arm.joints[:-1]])
    supported = np.ones(len(pose.tip), dtype=bool)
    for kg in (0, 2):
        effort = downward.active.effort(pose.hold(kg))
        supported &= (abs(effort) <= 0.90 * limits).all(axis=-1)
    areas = (
        neutral.cases["Active"].rated.area(neutral.mask.grid, 1.5),
        downward.cases["Active"].rated.area(downward.mask.grid, 2),
        np.count_nonzero(supported) * mask.grid.step**2,
    )
    return Trial(
        span,
        gap,
        peak_n,
        peak_screw,
        areas,
        float(np.median(neutral.cases["Active"].imbalance)),
    )
