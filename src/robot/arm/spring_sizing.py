"""Screen adjustable spring routes against the mounted Standard gravity curve."""

import math
from dataclasses import dataclass, replace

import numpy as np

from robot.arm import balance, catalog, clearance, hubs, parts
from robot.arm.spec import Arm, SpecError


@dataclass(frozen=True)
class Axis:
    name: str
    limits: tuple[float, float]  # mechanical degrees
    x: float
    z: float
    radius: float
    phase: float  # degrees

    @property
    def ideal_phase(self):
        return math.degrees(math.atan2(self.z, self.x))

    def demand(self, angles):
        return self.x * np.cos(angles) - self.z * np.sin(angles)

    def geometry(self, arm, radius, phase):
        if self.name == "lift":
            return replace(arm, balance=replace(arm.balance, lift_eye=radius))
        return replace(arm, arm=replace(arm.arm, anchor=radius, anchor_angle=phase))

    def slide(self, arm):
        return balance.slides(arm)[0 if self.name == "lift" else 1]


def axes(arm: Arm):
    lift, x, z = parts.gravity_moments(arm, mounted=True)
    lo, hi = arm.joints[arm.index["shoulder_lift"]].range
    fold = arm.joints[arm.index["elbow_flex"]].range[0]
    return (
        Axis("lift", (lo, hi), lift, 0, arm.balance.lift_eye, 0),
        Axis(
            "crank",
            (arm.drive.crank_min, hi - fold),
            x,
            z,
            arm.arm.anchor,
            arm.arm.anchor_angle,
        ),
    )


@dataclass(frozen=True)
class Route:
    angles: np.ndarray
    run: np.ndarray
    lever: np.ndarray
    thrust_ratio: np.ndarray


def route(axis, slide, heights):
    """Share one pulley calculation across cable lengths and catalog springs."""
    lo, hi = np.radians(axis.limits)
    # Include the exact cable extrema even when an eye passes vertical
    # between the one-degree samples.
    vertical = [q - slide.phase for q in (-math.pi / 2, math.pi / 2)]
    angles = np.unique(
        [
            *np.linspace(lo, hi, math.ceil(axis.limits[1] - axis.limits[0]) + 1),
            *(q for q in vertical if lo < q < hi),
        ]
    )
    values = []
    for height in heights:
        for q in angles:
            p = slide.pull(q, height)
            c = math.cos(p.tangent)
            values.append(
                (p.run, p.x * c + p.z * math.sin(p.tangent), c - math.cos(p.transfer))
            )
    return Route(angles, *np.array(values).T.reshape(3, len(heights), -1))


@dataclass(frozen=True)
class Trial:
    design: Arm
    residual: float
    peak_n: float
    screw_nm: float


def trials(axis, design, slide, heights, path, part):
    """Rank each upper travel stop. One line must work for every pose and height."""
    stock = catalog.load().extensions[part]
    b = design.balance
    # Short stiff corner sets maximum tension. Long free length sets preload.
    stiff = stock.rate + stock.rate_tolerance
    short = stock.free - stock.free_tolerance
    longest = min(
        stock.max_length,
        short + (stock.max_load - stock.initial) / stiff,
        b.return_height - b.pulley - slide.bottom - b.trial_gap,
    )
    step = b.trial_cable_step
    low = max(1, math.ceil((path.run[0].max() - longest) / step))
    high = math.ceil((path.run.min() - stock.free - stock.free_tolerance) / step)
    if high <= low:
        return
    cables = step * np.arange(low, high)[:, None]
    demand = axis.demand(path.angles)
    # A continuous taut route offers every torque between its sampled extrema.
    minimum, maximum = np.inf, -np.inf
    peak, screw = 0, 0
    for height, run, lever, ratio in zip(
        heights, path.run, path.lever, path.thrust_ratio, strict=True
    ):
        length = run - cables
        torque = lever * (stock.initial + stock.rate * (length - stock.free))
        minimum = np.minimum(minimum, torque)
        maximum = np.maximum(maximum, torque)
        force = stock.initial + stiff * (length - short)
        peak = np.maximum(peak, force.max(axis=1))
        # Raising torque bounds lowering torque. Check both tension corners
        # because the two strands can oppose the weight of the carriage.
        weak = stock.initial + (stock.rate - stock.rate_tolerance) * (
            length - stock.free - stock.free_tolerance
        )
        for tension in (force, weak):
            thrust = np.abs(ratio * tension + b.carriage_mass * 9.81).max(axis=1)
            screw = np.maximum(
                screw, thrust * slide.drive.lead / (math.tau * slide.drive.efficiency)
            )
        valid = (length.max(axis=1) <= longest) & (
            screw < slide.drive.torque_curve[0][1]
        )
        if not valid.any():
            break
        if height == heights[0] or height < design.arm.post:
            continue
        error = np.maximum(np.maximum(minimum - demand, demand - maximum), 0).max(
            axis=1
        )
        i = np.lexsort((screw, np.where(valid, error, np.inf)))[0]
        spring = replace(
            slide.spring,
            part=part,
            cable=float(cables[i, 0]),
            maximum=float(height),
            study_rate=None,
        )
        candidate = replace(design, balance=replace(b, **{axis.name: spring}))
        yield Trial(candidate, float(error[i]), float(peak[i]), float(screw[i]))


def search(arm, axis):
    """Best passing candidate per catalog part, ordered by peak motor effort."""
    b = arm.balance
    if (
        min(b.trial_cable_step, b.trial_guide_step) <= 0
        or b.trial_gap < 0
        or any(r <= 0 for r in b.trial_scales)
    ):
        raise SpecError("invalid balance search grid")
    baseline = axis.slide(arm)
    lower = baseline.limits[0]
    upper = hubs.balance_mount(arm).travel[1]
    heights = np.unique(
        [
            *np.arange(lower, upper, b.trial_guide_step),
            upper,
            baseline.limits[1],
            arm.arm.post,
        ]
    )
    # Changing an eye changes its plate. Rebuild the linkage for each trial,
    # carrying forward the unchanged bank's first moments just once.
    linkage = replace(arm, bank=replace(arm.bank, enabled=False))
    index = 0 if axis.name == "lift" else 1
    original = axes(linkage)[index]
    phases = np.unique(np.linspace(axis.phase, axis.ideal_phase, 5))
    choices = {part: [] for part in catalog.load().extensions}
    for scale in b.trial_scales:
        for phase in phases:
            design = axis.geometry(arm, axis.radius * scale, float(phase))
            try:
                slide = axis.slide(design)
            except SpecError:
                continue  # eye outside the pulley wrap or guide travel
            gaps = clearance.balance_gaps(design)
            if gaps["crank eye to A rod"] < b.trial_gap * 1000:
                continue
            if (
                axis.name == "lift"
                and clearance.lift_tab_gap(design, axis.limits[0]) < b.trial_gap * 1000
            ):
                continue
            try:
                updated = axes(axis.geometry(linkage, slide.radius, float(phase)))[
                    index
                ]
            except SpecError:
                continue  # e.g. no tangent left for the crank stop
            target = replace(
                axis,
                x=axis.x + updated.x - original.x,
                z=axis.z + updated.z - original.z,
            )
            path = route(axis, slide, heights)
            for part, options in choices.items():
                options.extend(trials(target, design, slide, heights, path, part))

    winners = []
    pack = clearance.RearPack.configured(arm)
    for options in choices.values():
        for option in sorted(options, key=lambda t: (t.residual, t.screw_nm)):
            design = option.design
            if min(clearance.balance_gaps(design).values()) < b.trial_gap * 1000:
                continue
            # Use the full rolling envelope without rebuilding cartridge masses.
            linkage = replace(design, bank=replace(design.bank, enabled=False))
            if (
                min(clearance.roll_balance_gaps(linkage, pack=pack).values())
                < b.trial_gap * 1000
            ):
                continue
            winners.append(option)
            break
    return sorted(winners, key=lambda t: (t.residual, t.screw_nm))


def requirement(arm, axis):
    """Unconstrained force curve at the installed radius and datum height."""
    design = axis.geometry(arm, axis.radius, axis.ideal_phase)
    slide = axis.slide(design)
    path = route(axis, slide, [slide.height])
    # Solve T = lever * (preload + k * travel) at the ideal eye phase.
    travel = path.run[0] - path.run.min()
    system = path.lever[0, :, None] * np.column_stack((np.ones_like(travel), travel))
    preload, rate = np.linalg.lstsq(system, axis.demand(path.angles), rcond=None)[0]
    return (
        rate,
        travel.max(),
        preload,
        preload + rate * travel.max(),
        clearance.balance_gaps(design)["crank eye to A rod"],
    )
