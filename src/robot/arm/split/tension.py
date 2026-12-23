"""Split only. Hand-slide a socket over a stationary screw at zero lift/fold."""

import math

from robot.arm import capstan, catalog, hubs, router
from robot.arm.solid import Solid, with_mass
from robot.arm.spec import SpecError
from robot.arm.split.bank import X, Y, Z, block, form


def travel(arm):
    c, t = arm.capstan, arm.split.tension
    return t.park + t.sleeve_back - c.stroke + t.overlap


def drive(arm, lift, engaged=False):
    """Local +distance points from the screw to the motor on either axis."""
    c, t = arm.capstan, arm.split.tension
    stock = catalog.load().capstan
    length = arm.links["upper_arm"].length
    x, y, z, sign = (
        (0, c.plane, arm.arm.shoulder_height - c.screw_radius, 1)
        if lift
        else (length, -hubs.elbow_plane(arm), -c.screw_radius, -1)
    )
    mx = t.motor_x[0 if lift else 1]
    motor = (mx - x) * sign
    a, b, h = stock.n20
    front = motor - a / 2
    r, w = t.shaft_radius, t.web
    sleeve = t.park - c.stroke + 2 * t.overlap
    if not (
        0 < t.overlap < c.stroke < t.park
        and t.sleeve_back >= 0
        and 0 < t.socket < t.park - c.stroke - t.fit
        and 0 < t.fit
        and (lift or 0 < t.guide_back < front - t.socket)
        and t.park + t.sleeve_back + sleeve < front - t.socket
        and 0 < r < r + t.fit < t.sleeve_radius
        and 0 < w < h
    ):
        raise SpecError("service sleeve cannot park or engage")

    def round_part(name, start, end, outer, bore, material):
        return Solid(
            "service_" + name,
            "tube",
            (outer, bore, end - start),
            (x + sign * (start + end) / 2, y, z),
            "x",
            material,
            arm.materials[material].density,
        )

    yield with_mass(
        Solid("service_n20", "box", stock.n20, (mx, y, z), "x", "motor", 0),
        stock.n20_mass,
    )
    yield round_part("shaft", t.park, front, r, 0, "aluminium")
    yield round_part(
        "socket",
        front - t.socket,
        front,
        catalog.load().bolts["m4"].head[0] / 2,
        r,
        "steel",
    )
    tip = t.park + t.sleeve_back - (travel(arm) if engaged else 0)
    if not lift and tip + sleeve >= t.guide_back - w / 2:
        raise SpecError("service sleeve reaches shaft guide")
    yield round_part("sleeve", tip, tip + sleeve, t.sleeve_radius, r + t.fit, "steel")

    if lift:
        layout = hubs.layout(arm)
        face = layout.lift_face + catalog.load().motors["gim8108"].boss[1] - layout.tb
        root = layout.side_half - w * 2
        yield form(
            arm,
            "service_mount",
            [
                block(
                    (mx, (face + y + b / 2) / 2, z), X, Y, (a / 2, face - y - b / 2, h)
                ),
                block(
                    ((mx + root) / 2, face - w / 2, z), X, Y, (mx - root, w, h), "join"
                ),
            ],
        )
        return

    # Open-bottom guide lets the long shaft lift into the socket from below.
    for guide in (False, True):
        station = length - t.guide_back if guide else mx
        width = w if guide else w * 2
        top = -arm.tube.outer / 4
        bottom = z + (r + w if guide else h / 2)
        sections = [
            block((station, 0, (top + bottom) / 2), X, Y, (width, w * 2, top - bottom)),
            router.cylinder(
                "cut", X * station, Y, X, arm.tube.outer / 2, -width, width
            ),
            block(
                (station, (y + w) / 2, bottom + w / 2), X, Y, (width, w - y, w), "join"
            ),
        ]
        if guide:
            axis = station * X + y * Y + z * Z
            sections.extend(
                [
                    router.cylinder(
                        "join", axis, Y, X, r + w + t.fit, -width / 2, width / 2
                    ),
                    router.cylinder("cut", axis, Y, X, r + t.fit, -width, width),
                    block(
                        axis - (r + w) * Z,
                        X,
                        Y,
                        (2 * width, 2 * (r + t.fit), 2 * (r + w)),
                        "cut",
                    ),
                ]
            )
        yield form(arm, "service_guide" if guide else "service_mount", sections)


REMOVABLE = ("service_shaft", "service_sleeve")


def solids(arm, name):
    if name in ("turret", "upper_arm"):
        for part in drive(arm, name == "turret"):
            if name == "turret" or part.name not in REMOVABLE:
                yield part
    if name in ("upper_arm", "elbow_hub"):
        c = arm.capstan
        bolt = catalog.load().bolts["m4"]
        # Keep the thin lock nearest the socket at both ends of the stroke.
        lift = name == "upper_arm"
        y = c.plane if lift else -hubs.elbow_plane(arm)
        nut_x = (-1 if lift else 1) * (bolt.thin_nut + bolt.nut[1]) / 2
        remaining = (c.stroke - bolt.thin_nut) / 2
        if remaining <= max(arm.split.tension.overlap, bolt.nut[1]):
            raise SpecError("service sleeve or screw end limits nut travel")
        yield Solid(
            "service_nut",
            "tube",
            (bolt.nut[0] / 2, bolt.diameter / 2, bolt.nut[1]),
            (nut_x, y, -c.screw_radius),
            "x",
            "steel",
            arm.materials["steel"].density,
        )
        yield Solid(
            "service_lock",
            "tube",
            (bolt.nut[0] / 2, bolt.diameter / 2, bolt.thin_nut),
            (0, y, -c.screw_radius),
            "x",
            "steel",
            arm.materials["steel"].density,
        )


def inertia_change(arm):
    """Horizontal lift-axis delta against the two original motor envelopes."""
    from robot.arm.split import takeoff

    length = arm.links["upper_arm"].length
    stock = catalog.load().capstan
    a, _, h = stock.n20
    old = stock.n20_mass * (
        length**2 + 2 * (arm.capstan.window_radius**2 + (a * a + h * h) / 12)
    )

    def moment(p, offset=0):
        return p.tensor[1][1] + p.mass * ((p.at[0] + offset) ** 2 + p.at[2] ** 2)

    new = sum(moment(p) for p in solids(arm, "upper_arm"))
    new += sum(moment(p, length) for p in solids(arm, "elbow_hub"))
    new += sum(moment(p) for p in takeoff.trims(arm))
    return new - old


def report(arm, slack):
    c, t = arm.capstan, arm.split.tension
    force = c.preload * c.drum / c.screw_radius
    torque = force * c.lead / (math.tau * c.efficiency)
    shaft = next(p for p in drive(arm, False) if p.name == "service_shaft")
    polar = math.pi * t.shaft_radius**4 / 2
    twist = torque * shaft.size[2] / (arm.split.shear_modulus * polar)
    yield "## Service tensioners · HOLD"
    yield ""
    yield f"Supported zero lift and fold only. Fit the removable elbow shaft. Slide each sleeve {travel(arm) * 1000:g} mm by hand. Lock, retract and remove the elbow shaft and sleeve before motion."
    yield ""
    yield f"At {c.preload:g} N preload the screw sees {force:.0f} N and requires {torque:.3f} N·m before thrust and guide friction. Verify continuous N20 output. Gross round aluminium shaft sees {torque * t.shaft_radius / polar / 1e6:.1f} MPa shear and {math.degrees(twist):.1f}° twist. Flats, stops, retention and thrust supports unresolved."
    yield ""
    for route in capstan.routes(arm):
        stroke = route.takeup * c.screw_radius / c.drum
        yield f"- {route.name} estimated elastic take-up needs {stroke * 1000:.2f} mm ({stroke / c.lead:.1f} turns), leaving {(c.stroke - stroke) * 1000:.2f} mm of full travel if started at the loose end."
    yield ""
    yield f"Horizontal lift inertia change {inertia_change(arm):+.6f} kg m² versus drum motors, including parked hardware and trim stacks, excluding follower pocket machining."
    ref = arm.split.counterweight
    span = arm.links["upper_arm"].length + math.tau * ref.radius
    stiffness = c.ea / span
    yield ""
    yield f"Independent captive stopper shims. Equal {t.shim_step * 1000:g} mm steps change nominal tension by {t.shim_step * stiffness:.1f} N per cord. Equal permanent length growth of {slack / stiffness * 1000:.3f} mm per cord would exhaust the modeled slack-side reserve at peak. Verify creep, phase and retention."
    yield ""
