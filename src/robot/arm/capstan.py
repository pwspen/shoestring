"""Open, uncrossed drives. Dimensions in metres, angles in radians."""

import math
from dataclasses import dataclass

from robot.arm import catalog
from robot.arm.spec import Arm, Capstan, SpecError


@dataclass(frozen=True)
class Route:
    name: str
    span: float
    tangent: float
    contact: float
    fleet: float
    stiffness: float
    cut: float
    sector: float
    takeup: float
    edge_margin: float


def lift_track(c: Capstan):
    """Half the lane separation, set by two inner hubs and a shim per side."""
    return c.track + catalog.load().sheets[c.lift_shim].thickness


def routes(arm: Arm, *, trial_track: float | None = None):
    c = arm.capstan
    for name, span, joint in zip(
        ("lift", "elbow"),
        (c.lift_span, arm.links["upper_arm"].length),
        arm.joints[1:3],
        strict=True,
    ):
        if span <= c.drum + c.pinion:
            raise SpecError("capstan wheels overlap")
        alpha = math.asin((c.drum - c.pinion) / span)
        tangent = span * math.cos(alpha)
        # Whole turns and the actual small-wheel contact arc. A
        # fractional wrap cannot be rounded up in the traction calculation.
        contact = c.wraps * math.tau + math.pi - 2 * alpha
        walk = c.pitch * contact / math.tau
        travel = c.drum * math.radians(joint.range[1] - joint.range[0])
        shift = c.pitch * travel / (math.tau * c.pinion)
        track = c.track
        if name == "lift":
            track = lift_track(c) if trial_track is None else trial_track
        fleet = math.atan2(abs(walk / 2 - track) + shift / 2, tangent)
        # The two strands together cover the large wheel's contact arc
        # when their outlets coincide at neutral tensioner adjustment.
        sector = math.pi + 2 * alpha
        length = 2 * tangent + math.hypot(contact * c.pinion, walk) + sector * c.drum
        yield Route(
            name,
            span,
            tangent,
            contact,
            fleet,
            2 * c.ea * c.drum**2 / tangent,
            length + 2 * c.allowance,
            sector,
            length * c.preload / c.ea,
            (c.width - walk - shift - c.cord) / 2,
        )


def tensions(c: Capstan, output: float):
    half = output / (2 * c.drum)
    return c.preload + half, c.preload - half


def traction(c: Capstan, route: Route):
    """Motor-side static slip threshold under equal strand stiffness."""
    return 2 * c.preload * c.pinion * math.tanh(c.friction * route.contact / 2)


def groove_volume(c: Capstan):
    """Round cutter's circular segment times the helix length."""
    r = c.groove_radius
    distance = r - c.depth
    section = r * r * math.acos(distance / r) - distance * math.sqrt(
        r * r - distance * distance
    )
    return section * c.width * math.hypot(1, math.tau * c.pinion / c.pitch)


def report(arm: Arm):
    c = arm.capstan
    stock = catalog.load().capstan
    peak = arm.motors[arm.joints[1].motor].peak
    high, low = tensions(c, peak * c.drum / c.pinion)
    screw = c.preload * c.drum / c.screw_radius * c.lead / (math.tau * c.efficiency)
    from robot.arm.lift_study import installed_report

    yield "## Shared capstan modules (HOLD)"
    yield ""
    yield from installed_report(arm)
    yield ""
    if arm.split.enabled:
        yield "One-piece printed pinions for fit only. Verify creep, journal retention and groove tracking before applying tension."
    else:
        yield f"Two drives with shared pinions and different drum stacks. Only custom turned part: removable 6061 pinion, quantity 2. Cable pitch Ø{2000 * c.pinion:g} mm, blank Ø{2000 * (c.pinion - c.cord / 2 + c.depth):g} × {c.width * 1000:g} mm, RH lead {c.pitch * 1000:g} mm, round groove R{c.groove_radius * 1000:g} × {c.depth * 1000:g} deep. See pinion profile and hardware/elbow.md before quoting."
    yield ""
    yield f"At {peak:g} N·m motor peak: {high:.0f}/{low:.0f} N, {high / stock.break_load:.1%} of bare break, {high / stock.cell_rating:.1%} of cell range. Estimated screw torque at rest {screw:.3f} N·m before thrust friction."
    yield ""
    yield "| Drive | Cut incl tails mm | Contact turns | Minimum μ | Grip N·m input | Fleet ° | Edge mm | Take-up mm | N·m/rad |"
    yield "|---|---:|---:|---:|---:|---:|---:|---:|---:|"
    for r in routes(arm):
        mu = math.log(high / low) / r.contact if low > 0 else math.inf
        yield f"| {r.name} | {r.cut * 1000:.0f} | {r.contact / math.tau:.2f} | {mu:.3f} | {traction(c, r):.1f} | {math.degrees(r.fleet):.2f} | {r.edge_margin * 1000:.2f} | {r.takeup * 1000:.1f} | {r.stiffness:.0f} |"

    yield ""
    yield "Neutral cut estimate only. Index both sectors for payout and measure the adjusted path before splicing. Lift outlets face up at mid travel. Standard elbow sectors use the machining datum."
    yield ""
    loads = bearing_loads(arm)
    yield (
        "Estimated maximum static radial load per 6708 with 1 kg at the hand and the lift spring at catalogue maximum. "
        + ", ".join(f"{key} {value:.0f} N" for key, value in loads.items())
        + f". Provisional C0 {catalog.load().bearings['6708'].static_load:g} N. Check moment loads, redundant bearing alignment and dynamic life."
    )
    yield ""
    yield "HOLD grip, splices, sensor pins, lock, stock spacers, cable routing and laser bearing fits. Confirm N20 continuous torque under load before purchase."
    yield ""


def pinion_commands(arm: Arm):
    """Single-piece pinion master. Axis Z, dimensions in mm, centred on datum."""
    stock = catalog.load()
    c = arm.capstan
    body = "Capstan"
    target = {"targets": [body]}
    length = (c.width + 2 * c.journal_length) * 1000
    width = c.width * 1000

    def cylinder(name, r, h, op, xy=(0, 0)):
        return {
            "command": "solid.cylinder",
            "params": {
                "name": name,
                "base": [*xy, -h / 2],
                "radius": r,
                "height": h,
                "operation": op,
                **({"body_name": body} if op == "new" else target),
            },
        }

    yield cylinder("Bearing journals", stock.bearings["6708"].bore * 500, length, "new")
    blank = (c.pinion - c.cord / 2 + c.depth) * 1000
    yield cylinder("Groove blank", blank, width, "join")
    yield cylinder("Through bore", c.bore * 500, length * 2, "cut")
    pattern = stock.motors["gim8108"].output_holes
    for i in range(pattern.count):
        angle = i * math.tau / pattern.count
        xy = [pattern.circle * 500 * f(angle) for f in (math.cos, math.sin)]
        yield cylinder(
            f"Clamp bolt {i + 1}",
            stock.bolts[pattern.thread].clearance * 500,
            length * 2,
            "cut",
            xy,
        )
    # Lead in and out in air. End the cut beyond both shoulders.
    height = width + 2 * c.pitch * 1000
    yield {
        "command": "solid.coil",
        "params": {
            "name": "RH round cable channel",
            "operation": "cut",
            **target,
            "diameter": 2 * (blank + (c.groove_radius - c.depth) * 1000),
            "section": "circular",
            "section_size": 2000 * c.groove_radius,
            "section_position": "center",
            "base": [0, 0, -height / 2],
            "pitch": c.pitch * 1000,
            "height": height,
            "clockwise": False,
        },
    }


def strand(arm: Arm, route: Route, sign: int, fraction: float = 0.5):
    """Open belt common tangent in the carrier frame, pinion to drum."""
    c = arm.capstan
    nx = (c.pinion - c.drum) / route.span
    nz = sign * route.tangent / route.span
    lift = route.name == "lift"
    joint = arm.joints[1 if lift else 2]
    x, z = (0, arm.arm.shoulder_height - route.span) if lift else (0, 0)
    if lift:
        nx, nz = -nz, nx
    # A positive lift turns about -Y. The RH pinion traverses
    # the whole output travel relative to its own carrier.
    move = (
        (fraction - 0.5)
        * math.radians(joint.range[1] - joint.range[0])
        * joint.ratio
        * c.pitch
        / math.tau
    )
    from robot.arm.hubs import elbow_plane

    lane = c.plane if lift else -elbow_plane(arm)
    start = (
        x + c.pinion * nx,
        lane
        + sign * c.pitch * route.contact / (2 * math.tau)
        + (move if lift else -move),
        z + c.pinion * nz,
    )
    dx, dz = (0, route.span) if lift else (route.span, 0)
    track = lift_track(c) if lift else c.track
    end = (x + dx + c.drum * nx, lane + sign * track, z + dz + c.drum * nz)
    return start, end


def sweep(arm: Arm, pack=None):
    """Clearance in mm. Check the elbow runs against the full-roll bank.
    Each section is a finite cylinder. Inflate samples by half a step
    along the tangent and bound axial walk over the whole travel.
    """
    import numpy as np

    from robot.arm.clearance import RearPack

    c = arm.capstan
    lift, elbow = routes(arm)
    pack = pack or RearPack.configured(arm)
    from robot.arm.lift_study import installed_gaps

    gaps = installed_gaps(arm)
    for route in (lift, elbow):
        gaps[route.name + " ties"] = pillar_gap(arm, route) / 1000
    # Project the stepper and guide clearance onto Y. The drum lip
    # also has to clear the top of the turret base.
    stock = catalog.load()
    from robot.arm import hubs

    L = hubs.layout(arm)
    if not arm.split.enabled:
        near = min(
            abs(p[1]) for f in (0, 1) for s in (-1, 1) for p in strand(arm, lift, s, f)
        )
        gaps["lift run to stepper"] = (
            near - c.cord / 2 - abs(arm.balance.lift.lane) - stock.adjuster.motor[1] / 2
        )
    gaps["lift lip to base"] = (
        arm.arm.shoulder_height - L.base_z - L.tb - c.drum - c.guide_lip
    )
    gaps["drum guide to support"] = (
        c.bearing_pitch / 2
        - L.t / 2
        - lift_track(c)
        - stock.sheets[c.rim].thickness / 2
        - c.cheek
    )
    if pack:
        gaps["bank to drum axial"] = pack.setback - c.drum - c.guide_lip
        lo, hi = arm.joints[2].range
        angles = np.linspace(lo, hi, math.ceil((hi - lo) * 4) + 1)
        q = np.radians(angles[:, None])
        n = math.ceil(elbow.tangent * 1000)
        for sign in (-1, 1):
            start, end = strand(arm, elbow, sign)
            x, y, z = np.linspace(start, end, n + 1).T
            start_y = np.array(
                [
                    strand(arm, elbow, sign, f)[0][1]
                    for f in np.linspace(0, 1, len(angles))
                ]
            )
            y = start_y[:, None] + (end[1] - start_y[:, None]) * np.linspace(
                0, 1, n + 1
            )
            u = (x - elbow.span + 1j * z) * np.exp(1j * q)
            radial = np.hypot(u.imag - arm.links["elbow_hub"].end[2], y)
            best = math.inf
            for section in pack.sections():
                axial = (
                    abs(u.real + section.setback + section.length / 2)
                    - section.length / 2
                )
                gap = np.maximum(axial, radial - section.radius)
                best = min(best, float(gap.min()))
            gaps[f"elbow run {sign} to bank"] = (
                best - c.cord / 2 - elbow.tangent / (2 * n)
            )
    return {k: float(v) * 1000 for k, v in gaps.items()}


def bearing_loads(arm: Arm, payload: float = 1):
    """Worst aligned static radial contributions. No credit for the 688s.

    A strand between the two supports contributes to both. An overhung
    load reverses one reaction, so sum magnitudes before comparing C0.
    """
    from robot.arm import balance, hubs, parts

    c = arm.capstan
    bodies, _ = parts.assembly(arm, mounted=True)
    radius = c.drum
    peak = arm.motors[arm.joints[1].motor].peak * radius / c.pinion

    def pair(lo, hi, loads):
        left = right = 0
        for y, f in loads:
            left += abs(f * (hi - y) / (hi - lo))
            right += abs(f * (y - lo) / (hi - lo))
        return max(left, right)

    def lines(centre, sign):
        track = lift_track(c) if centre > 0 else c.track
        return list(
            zip(
                (centre - track, centre + track),
                tensions(c, sign * peak),
                strict=True,
            )
        )

    distal = [(0, payload * 9.81)]
    for body, solids in bodies.items():
        if body not in ("upper_arm", "turret"):
            mass, com, _ = parts.mass_properties(solids)
            distal.append((com[1], mass * 9.81))
    mass, com, _ = parts.mass_properties(bodies["upper_arm"])
    spring = balance.slides(arm)[0].spring
    gravity = distal + [(com[1], mass * 9.81)]
    gravity.extend((lane, spring.stock.max_load) for lane in spring.lanes)
    # No credit for the two small fork bearings. Bound the extra radial pull
    # from both opposed spring cords by their sum at nominal preload.
    passive = []
    if arm.split.enabled:
        ref = arm.split.counterweight
        passive = [(ref.lane + ref.channel, 2 * ref.preload)]
        crank = arm.balance.crank
        gravity.extend((lane, crank.stock.max_load) for lane in crank.lanes)
    pinion = elbow = lift = 0
    span = c.width + c.journal_length
    for s in (-1, 1):
        # The pinion contact walks toward either end at the travel limits.
        for route, j in zip(routes(arm), arm.joints[1:3], strict=True):
            half = c.pitch * route.contact / (2 * math.tau)
            walk = c.width / 2 - c.cord / 2 - route.edge_margin - half
            for end in (-walk, walk):
                loads = zip(
                    (end - half, end + half), tensions(c, s * peak), strict=True
                )
                pinion = max(pinion, pair(-span / 2, span / 2, loads))
        out = c.plane + c.bearing_pitch / 2
        drive = -hubs.elbow_plane(arm)
        elbow = max(
            elbow,
            pair(
                drive - c.bearing_pitch / 2,
                drive + c.bearing_pitch / 2,
                distal + lines(drive, s) + passive,
            ),
        )
        for other in (-1, 1):
            lift = max(
                lift,
                pair(
                    -hubs.lift_return(arm),
                    out,
                    gravity + lines(drive, s) + lines(c.plane, other) + passive,
                ),
            )
    return {"pinion": pinion, "elbow": elbow, "lift": lift}


def pillar_gap(arm: Arm, route: Route):
    """Minimum surface gap to pinion ties over lift rotation, in mm."""
    import numpy as np

    from robot.arm import hubs

    lift = route.name == "lift"
    pinion = hubs.capstan_pinion(arm, route.name, 0, 0, 1 if lift else -1)
    posts = [p for p in pinion if "_pillar" in p.name]
    lo, hi = arm.joints[1].range
    angles = (
        np.radians(np.linspace(lo, hi, math.ceil(hi - lo) * 4 + 1))
        if not lift
        else np.zeros(1)
    )
    gap = math.inf
    for sign in (-1, 1):
        (x, _, z), (u, _, w) = strand(arm, route, sign)
        p = complex(x, z) + (
            complex(0, route.span - arm.arm.shoulder_height) if lift else 0
        )
        tangent = complex(u - x, w - z) / route.tangent
        for post in posts:
            delta = (
                complex(post.at[0], post.at[2]) * np.exp(-1j * angles) - p
            ) / tangent
            distance = np.min(abs(delta - np.clip(delta.real, 0, route.tangent)))
            gap = min(gap, distance - post.size[0] - arm.capstan.cord / 2)
    return float(gap) * 1000
