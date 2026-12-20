"""Vertical lift drive packaging bounds for the installed arm and trial spans."""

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
    route = next(capstan.routes(trial, trial_track=c.track))
    lanes = c.pitch * route.contact / math.tau
    best = next(capstan.routes(trial, trial_track=lanes / 2))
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
    _, carrier = hubs.lift_fastener(arm)
    inner = carrier - c.lift_washer - stock.bolts["m3"].head[1]
    radius = max(layout.side_half, pan_radius, c.pinion + c.cord / 2)
    bottom = rise + shoulder - span - radius
    # Bound all projections including the inward screw heads at x=0.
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
        inner - max(hubs.pan_flange_radius(arm), pan_radius, arm.frame.pan_tube[0] / 2),
        floor,
        span - drop - radius,
        span - c.drum - c.guide_lip - radius,
    )


def installed_gaps(arm: spec.Arm):
    """Full-pan envelope clearances in metres, including the pinion ties."""
    fit = check(arm, arm.capstan.lift_span, arm.frame.pan_rise)
    return {
        "lift mount to table": fit.table,
        "lift mount to ground disc": fit.plate,
        "lift mount to pedestal": fit.riser,
        "lift strands to deck": fit.floor,
        "lift mount to deck": fit.mount_gap,
        "lift mount to drum": fit.wheel_gap,
    }


def installed_report(arm: spec.Arm):
    c = arm.capstan
    lift = next(capstan.routes(arm))
    yield f"Lift motor {1000 * c.lift_span:g} mm below drum, pan rise {1000 * arm.frame.pan_rise:g} mm. HOLD mounting loads, wiring, tolerances and bearing retention."
    yield f"Lane separation {2000 * capstan.lift_track(c):g} mm. Peak fleet angle {math.degrees(lift.fleet):.3f}° (limit {arm.lift_study.fleet_limit:g}°)."
    for name, gap in installed_gaps(arm).items():
        yield f"- {name} = {1000 * gap:.3f} mm"


def report(arm: spec.Arm):
    study = arm.lift_study
    yield from installed_report(arm)
    yield ""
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
