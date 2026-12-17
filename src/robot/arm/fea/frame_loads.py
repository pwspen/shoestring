"""Static loads in local sheet axes. Port wrenches use N and N mm."""

import math
from dataclasses import dataclass

import numpy as np

from robot.arm import balance, catalog, hubs, parts, stops
from robot.arm.fea.relief import web_sheet


@dataclass(frozen=True)
class Case:
    name: str
    loads: dict[int, tuple[float, ...]]
    pad: tuple[float, float] | None = None


def peak(arm, name):
    return parts.torque_limits(arm, arm.joints[arm.index[name]])[1]


def motor(arm, p):
    """Apply the motor reactions as tangential forces around a bolt circle."""
    side = p.name == "turret_side"
    ids = [
        i
        for i, h in enumerate(p.holes)
        if h.note == ("GIM housing" if side else "GIM boss")
    ]
    torque = peak(arm, "shoulder_lift")
    pan = 0
    if side:
        layout = hubs.layout(arm)
        pan = peak(arm, "shoulder_pan") / (
            layout.lift_face - layout.elbow_face + layout.tb
        )
        torque = max(torque, peak(arm, "elbow_flex"))
    for label, moment, fx, fz in [
        ("torque", torque, 0, 0),
        ("side", 0, 0, arm.frame_study.side_force),
        ("combined", torque, -pan, arm.frame_study.side_force),
        ("reverse", torque, -pan, -arm.frame_study.side_force),
    ]:
        loads = {}
        for i in ids:
            x, y = p.holes[i].at
            scale = moment / (x * x + y * y)
            loads[i] = (
                (fx - scale * y) / len(ids),
                scale * x / len(ids),
                fz / len(ids),
                0.0,
                0.0,
                0.0,
            )
        yield Case(label, loads)


def route(slide, angle, height):
    """Split the front pulley load into screw thrust and a rail force couple."""
    pull = slide.pull(angle, height)
    t = pull.tension
    b = slide.frame
    lo, hi = b.rail_ties
    rear_x = t * math.sin(pull.transfer)
    rear_z = -t * (1 + math.cos(pull.transfer))
    fx = t * math.sin(pull.tangent) - rear_x
    fz = t * (math.cos(pull.transfer) - math.cos(pull.tangent))
    # Moments about the lower guide height on the screw centreline.
    moment = (
        (b.rear - b.pulley) * fz
        - (height - lo) * fx
        + b.guide_offset * b.carriage_mass * 9.81
    )
    upper = -moment / (hi - lo)
    return np.array([[fx - upper, 0.0], [upper, 0.0], [rear_x, rear_z]]), pull


def poses(arm):
    """Include both ends of travel and the most heavily loaded reachable pose."""
    slides = balance.slides(arm)
    lift, fold, crank = stops.cushions(arm)[1:]
    for level in (0, 1):
        heights = [s.limits[level] for s in slides]

        def routes(q, heights=heights):
            return [
                route(slide, angle, h)
                for slide, angle, h in zip(slides, q, heights, strict=True)
            ]

        angles = [
            (a, a - f)
            for a in np.linspace(lift.low, lift.high, 17)
            for f in np.linspace(fold.low, fold.high, 17)
            if a - f >= crank.low
        ]
        most = max(
            angles,
            key=lambda q: sum(
                s.pull(angle, h).tension
                for s, angle, h in zip(slides, q, heights, strict=True)
            ),
        )
        yield ("high" if level else "low"), routes(most)
        if level:
            yield "raised", routes((lift.high, lift.high - fold.low))
            yield "folded", routes((lift.high, lift.high - fold.high))


def pad(arm):
    stop = stops.cushions(arm)[1]
    force = stop.stiffness * stop.stroke
    return hubs.radial(force, math.degrees(stop.high) + 90)


def webs(arm, joined):
    share = 1 if joined else 0.5
    for name, routes in poses(arm):
        loads = {}
        for i, forces in enumerate(zip(*(r[0] for r in routes), strict=True), 2):
            fx, fz = sum(forces) * share
            # Share the net lane couple equally between the back-to-back webs.
            mx, my = (
                (forces[0] * arm.balance.lift.lane + forces[1] * arm.balance.crank.lane)
                * 1000
                * share
            )
            loads[i] = (fx, fz, 0.0, -my, mx, 0.0)
        yield Case(name, loads)
        if name == "high":
            yield Case(
                "centred", {i: (*v[:3], 0.0, 0.0, 0.0) for i, v in loads.items()}
            )
        if name == "raised":
            yield Case("upper_stop", loads, tuple(v * share for v in pad(arm)))


def deck(arm, p):
    """Return in-plane web forces to the deck via a pinned toe and sliding heel."""
    web = web_sheet(arm)
    heel, toe = (h.at for h in web.holes[:2])
    c = catalog.load()
    for name, routes in poses(arm):
        forces = routes[0][0] + routes[1][0]
        fx, fz = forces.sum(axis=0)
        moment = sum(
            (h.at[0] - toe[0]) * z - (h.at[1] - toe[1]) * x
            for h, (x, z) in zip(web.holes[2:], forces, strict=True)
        )
        back = moment / (heel[0] - toe[0])
        loads = {}
        for i, h in enumerate(p.holes):
            if h.note == "web to U angle":
                loads[i] = (fx / 2, 0.0, (fz - back) / 2, 0.0, 0.0, 0.0)
            elif h.note == "angle foot" and h.at[0] == heel[0]:
                loads[i] = (0.0, 0.0, back / 2, 0.0, 0.0, 0.0)
            elif h.note in ("stepper foot", "fixed spring eye"):
                lane = 0 if h.at[1] > 0 else 1
                pull = routes[lane][1]
                weight = (c.adjuster.motor_mass + c.adjuster.guide_mass) * 9.81
                load = (
                    pull.tension
                    if h.note == "fixed spring eye"
                    else -(pull.thrust + weight) / 4
                )
                loads[i] = (0.0, 0.0, load, 0.0, 0.0, 0.0)
        yield Case(name, loads)
    ids = [i for i, h in enumerate(p.holes) if h.note == "pan dog"]
    for i, stop in enumerate(stops.cushions(arm)):
        if i == 2:
            continue
        if i == 0:
            force = hubs.radial(stop.stiffness * stop.stroke, arm.stops.pan_phase + 90)
            yield Case(
                "pan_dog",
                {
                    j: (force[0] / len(ids), force[1] / len(ids), 0.0, 0.0, 0.0, 0.0)
                    for j in ids
                },
            )
        else:
            # Static lower stop force at the pad, resolved at the angle feet.
            crank = i == 3
            angle = math.degrees(stop.low) + (arm.stops.crank_phase if crank else 0)
            x, z = hubs.radial(
                stop.radius, angle, 0 if crank else -arm.stops.collar_radius
            )
            fx, fz = hubs.radial(stop.stiffness * stop.stroke, angle - 90)
            target = hubs.layout(arm).crank_y + arm.stops.foot_y
            feet = [
                j
                for j, h in enumerate(p.holes)
                if h.note == "angle foot"
                and h.at[0] == arm.stops.chock_x
                and math.isclose(h.at[1], target) == crank
            ]
            dz = z + arm.arm.shoulder_height - hubs.layout(arm).base_z + p.thickness / 2
            my = 1000 * (dz * fx - (x - arm.stops.chock_x) * fz)
            yield Case(
                "crank_stop" if crank else "lift_stop",
                {
                    j: (fx / len(feet), 0.0, fz / len(feet), 0.0, my / len(feet), 0.0)
                    for j in feet
                },
            )


def cases(arm, p, *, joined=False):
    if p.name == "balance_web":
        return list(webs(arm, joined))
    if p.name == "balance_plate":
        return list(deck(arm, p))
    return list(motor(arm, p))
