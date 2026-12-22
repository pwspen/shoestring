"""Fit the fixed shoulder springs to a pinch payload and screen their geometry.

Gravity on the straight-wrist pinch splits into two single-angle groups, one
on the lift axis and one on the absolute forearm angle, each x cos q + z sin q
with a payload term of the same form. Each fixed spring cancels one group, so
the working line of each is chosen for the bias load in `split.counterweight`.
"""

import math
import sys
from dataclasses import dataclass, replace

import numpy as np

from robot.arm import balance
from robot.arm.spec import Arm, SpecError
from robot.arm.split import check


@dataclass(frozen=True)
class Group:
    """Gravity about one spring axis, empty plus a per-kilogram slope."""

    name: str
    index: int  # slide order in balance.slides
    limits: tuple[float, float]  # mechanical degrees
    x: float
    z: float
    dx: float
    dz: float

    def demand(self, angles: np.ndarray, kg: float) -> np.ndarray:
        return (self.x + kg * self.dx) * np.cos(angles) + (
            self.z + kg * self.dz
        ) * np.sin(angles)

    def angles(self, step: float = 1.0) -> np.ndarray:
        lo, hi = self.limits
        return np.radians(np.arange(lo, hi + 1e-9, step))


@dataclass(frozen=True)
class Fit:
    cable: float  # working line, metres
    peak: float  # worst absolute residual over travel at the fitted load, N·m
    tension: tuple[float, float]  # over travel at that line, N
    length: float  # longest eye to eye, metres


def groups(arm: Arm) -> tuple[Group, Group]:
    """Same decomposition as holding.loads, with the 1 kg rows as the slope."""
    horizontal, vertical = (check.measures(arm, t, 0) for t in (0, 90))

    def moments(sample):
        empty, loaded = sample["joint_hold"]
        shoulder, elbow = empty[:2]
        ds, de = (loaded - empty)[:2]
        return (shoulder + elbow, -elbow), (ds + de, -de)

    (xu, xf), (dxu, dxf) = moments(horizontal)
    (zu, zf), (dzu, dzf) = moments(vertical)
    lift = arm.joints[arm.index["shoulder_lift"]].range
    fore = (
        arm.drive.crank_min,
        lift[1] - arm.joints[arm.index["elbow_flex"]].range[0],
    )
    return (
        Group("lift", 0, lift, xu, zu, dxu, dzu),
        Group("crank", 1, fore, xf, zf, dxf, dzf),
    )


def lever(slide: balance.Slide, angles: np.ndarray):
    """Cable run and torque per newton of tension at each angle."""
    pulls = [slide.pull(q) for q in angles]
    run = np.array([p.run for p in pulls])
    arm = np.array(
        [p.x * math.cos(p.tangent) + p.z * math.sin(p.tangent) for p in pulls]
    )
    return run, arm


def fit(arm: Arm, group: Group, slide: balance.Slide | None = None, kg=None) -> Fit:
    """Best working line for the installed geometry, at 0.1 mm, for the bias."""
    s = balance.slides(arm)[group.index] if slide is None else slide
    kg = arm.split.counterweight.bias[group.index] if kg is None else kg
    k = s.spring
    stock = k.stock
    q = group.angles()
    run, arm_length = lever(s, q)
    stiff = k.count * (stock.rate + stock.rate_tolerance)
    short = stock.free - stock.free_tolerance
    longest = min(
        stock.max_length,
        short
        + (k.max_load - k.initial - k.count * arm.split.counterweight.load_reserve)
        / stiff,
    )
    step = 0.0001
    lo = run.max() - longest
    hi = run.min() - stock.free - stock.free_tolerance
    if hi <= lo:
        raise SpecError("no working line keeps this spring taut within its rating")
    cables = np.arange(math.ceil(lo / step), math.floor(hi / step) + 1) * step
    if not len(cables):
        raise SpecError("no working line keeps this spring taut within its rating")
    length = run[None, :] - cables[:, None]
    tension = np.where(length < k.free, 0.0, k.initial + k.rate * (length - k.free))
    residual = np.abs(group.demand(q, kg)[None, :] - arm_length[None, :] * tension)
    worst = residual.max(axis=1)
    i = int(worst.argmin())
    return Fit(
        float(cables[i]),
        float(worst[i]),
        (float(tension[i].min()), float(tension[i].max())),
        float(length[i].max()),
    )


def residual(arm: Arm, group: Group, kg: float) -> float:
    """Worst absolute error of the installed spring against the group, N·m."""
    s = balance.slides(arm)[group.index]
    q = group.angles()
    torque = np.array([s.pull(v).torque for v in q])
    return float(np.abs(group.demand(q, kg) - torque).max())


def geometry(arm: Arm, group: Group, radius: float, post: float, phase: float) -> Arm:
    """The arm with one group's eye radius, guide height and phase changed."""
    b = arm.balance
    c = arm.split.counterweight
    if group.index == 0:
        posts = (post, c.posts[1])
        return replace(
            arm,
            balance=replace(
                b, lift_eye=radius, lift=replace(b.lift, minimum=post, maximum=post)
            ),
            arm=replace(arm.arm, post=post),
            split=replace(
                arm.split, counterweight=replace(c, lift_eye=radius, posts=posts)
            ),
        )
    posts = (c.posts[0], post)
    return replace(
        arm,
        balance=replace(b, crank=replace(b.crank, minimum=post, maximum=post)),
        arm=replace(arm.arm, anchor=radius, anchor_angle=phase),
        split=replace(
            arm.split,
            counterweight=replace(c, elbow_eye=radius, phase=phase, posts=posts),
        ),
    )


def screen(arm: Arm, group: Group, kg=None):
    """Best line for each nearby radius, guide height and phase, best first."""
    b = arm.balance
    c = arm.split.counterweight
    radius0 = c.lift_eye if group.index == 0 else c.elbow_eye
    post0 = c.posts[group.index]
    phase0 = 0.0 if group.index == 0 else c.phase
    steps = np.arange(-2, 3)
    phases = (0.0,) if group.index == 0 else tuple(phase0 + 4 * steps)
    rows = []
    for radius in radius0 + b.trial_guide_step * steps:
        for post in post0 + b.trial_guide_step * steps:
            for phase in phases:
                try:
                    trial = geometry(arm, group, radius, post, phase)
                    result = fit(trial, group, kg=kg)
                except SpecError:
                    continue
                rows.append((result.peak, radius, post, phase, result))
    rows.sort(key=lambda row: row[0])
    return rows


def lines(arm: Arm):
    c = arm.split.counterweight
    for group in groups(arm):
        s = balance.slides(arm)[group.index]
        bias = c.bias[group.index]
        best = fit(arm, group)
        installed = {kg: residual(arm, group, kg) for kg in (0, bias, 2 * bias)}
        yield (
            f"- {group.name}: {s.spring.count} × {s.spring.part}, eye {s.radius * 1000:g} mm, "
            f"guide {s.height * 1000:g} mm, line {s.spring.cable * 1000:.1f} mm "
            f"(best {best.cable * 1000:.1f} mm for {bias * 1000:.0f} g, "
            f"{best.tension[0]:.0f}–{best.tension[1]:.0f} N total). Peak residual "
            + ", ".join(
                f"{v:.3f} N·m at {kg * 1000:.0f} g" for kg, v in installed.items()
            )
        )


def main() -> None:
    from robot.arm import spec

    arm = spec.load(split=True)
    print("\n".join(lines(arm)))
    for group in groups(arm):
        print(f"\n{group.name}: best lines near the installed geometry")
        for peak, radius, post, phase, result in screen(arm, group)[:8]:
            print(
                f"  peak {peak:.3f} N·m  eye {radius * 1000:.0f} mm  guide {post * 1000:.0f} mm"
                f"  phase {phase:g}°  line {result.cable * 1000:.1f} mm  "
                f"{result.tension[0]:.0f}–{result.tension[1]:.0f} N"
            )


if __name__ == "__main__":
    sys.exit(main())
