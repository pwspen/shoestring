"""Vertical lift drive packaging bounds. No changes to installed solids."""

import math
from dataclasses import dataclass, replace

from robot.arm import capstan, catalog, hubs, spec


@dataclass(frozen=True)
class Fit:
    span: float
    lanes: float
    tolerance: float
    stock_angle: float
    best_angle: float
    table: float
    plate: float
    riser: float
    floor: float
    mount_gap: float
    wheel_gap: float

    def required_rise(self, clearance: float) -> float:
        return max(0.0, clearance - min(self.table, self.plate))


def check(arm: spec.Arm, span: float, rise: float = 0.0) -> Fit:
    """Raise the pan assembly on a concentric pedestal above the fixed disc.

    Distances in metres, angles in degrees. Negative tolerance means even
    perfect centring cannot accommodate groove travel over the lift range.
    """
    c = replace(arm.capstan, lift_span=span)
    trial = replace(arm, capstan=c)
    route = next(capstan.routes(trial))
    lanes = c.pitch * route.contact / math.tau
    centred = replace(trial, capstan=replace(c, track=lanes / 2))
    best = next(capstan.routes(centred))
    limit = math.radians(arm.lift_study.fleet_limit)
    tolerance = 2 * route.tangent * (math.tan(limit) - math.tan(best.fleet))

    layout = hubs.layout(arm)
    stock = catalog.load()
    housing = stock.motors["gim8108"].housing
    assert housing
    pan_radius = housing[0] / 2
    plate = hubs.stationary(arm)[0]
    shoulder = arm.links["turret"].end[2] + hubs.balance_mount(arm).plate.thickness
    # Reserve a round motor mounting land also around both bearing plates.
    # With the ties pointing down, this bounds the existing hole pads.
    inner = c.plane - (c.width + c.journal_length + layout.t) / 2
    radius = max(layout.side_half, pan_radius, c.pinion + c.cord / 2)
    bottom = rise + shoulder - span - radius
    # At x=0 the lowest reserved point sweeps a circle of radius inner.
    # The fixed disc and table are concentric and flat throughout pan.
    plate_gap = bottom if inner <= plate.size[0] / 2 else math.inf

    # Distance normal to either external tangent from the lowest floor
    # corner, in the x-z projection. Floor and shoulder rise together.
    drop = arm.links["turret"].end[2] - layout.base_z
    floor = (
        c.drum
        - (drop * (c.drum - c.pinion) + arm.arm.turret_width / 2 * route.tangent) / span
        - c.cord / 2
    )
    return Fit(
        span,
        lanes,
        tolerance,
        math.degrees(route.fleet),
        math.degrees(best.fleet),
        bottom + plate.size[2],
        plate_gap,
        inner - pan_radius,
        floor,
        span - drop - radius,
        span - c.drum - c.guide_lip - radius,
    )


def report(arm: spec.Arm):
    study = arm.lift_study
    yield "HOLD | mm, degrees | plate gaps by pan rise (negative = overlap)"
    headings = " ".join(f"{r * 1000:6.0f}" for r in study.rises)
    yield (
        " span  stock   best   lanes   ±limit   rise   rope  mount  wheel   " + headings
    )
    for span in study.spans:
        fit = check(arm, span)
        gaps = " ".join(f"{(fit.plate + r) * 1000:6.2f}" for r in study.rises)
        limit = f"{fit.tolerance * 1000:.3f}" if fit.tolerance > 0 else "none"
        yield (
            f"{span * 1000:5.0f}  {fit.stock_angle:.3f}  {fit.best_angle:.3f}"
            f"  {fit.lanes * 1000:6.3f}  {limit:>7}"
            f"  {fit.required_rise(study.clearance) * 1000:6.2f}"
            f"  {fit.floor * 1000:5.1f}  {fit.mount_gap * 1000:5.1f}"
            f"  {fit.wheel_gap * 1000:5.1f}   {gaps}"
        )


if __name__ == "__main__":
    print(*report(spec.load(split=True)), sep="\n")
