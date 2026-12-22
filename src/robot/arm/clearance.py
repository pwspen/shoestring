"""Conservative local linkage checks in the upper-arm frame.

Sweep flexion and enclose every roll position in the radius of the farthest
box corner. A positive separating-axis gap bounds separation from below.
This checks specific interference risks, not arbitrary self-collision.
"""

import math
from dataclasses import dataclass, replace

import numpy as np

from robot.arm import catalog, hubs, parts, platform, stops
from robot.arm.solid import Solid
from robot.arm.spec import Arm


@dataclass(frozen=True)
class Envelope:
    """Oriented side-view rectangle with a fixed transverse interval."""

    x: np.ndarray
    z: np.ndarray
    angle: np.ndarray
    y: float
    hx: float | np.ndarray
    hy: float | np.ndarray
    hz: float | np.ndarray
    round: bool = False  # a circle of radius hx in side view, at any angle

    def gap(self, other: "Envelope") -> float:
        axes = [np.full_like(self.angle, abs(self.y - other.y) - self.hy - other.hy)]
        for a, b in ((self, other), (other, self)):
            dx, dz = b.x - a.x, b.z - a.z
            c, s = np.cos(a.angle), np.sin(a.angle)
            u, v = abs(np.cos(b.angle - a.angle)), abs(np.sin(b.angle - a.angle))
            if b.round:
                bx = bz = b.hx
            else:
                bx, bz = b.hx * u + b.hz * v, b.hz * u + b.hx * v
            axes.extend(
                (
                    abs(dx * c + dz * s) - a.hx - bx,
                    abs(dz * c - dx * s) - a.hz - bz,
                )
            )
        return float(np.maximum.reduce(axes).min())


def _mount_gaps(
    arm: Arm,
    L: hubs.Layout,
    side: float,
    crank: list[Solid],
    bridge: list[Envelope],
    inner_rod: list[Envelope],
) -> dict[str, float]:
    """Lower bounds in mm over the full permitted lift and flexion range."""
    c, d = catalog.load(), arm.drive
    low, high = arm.joints[arm.index["shoulder_lift"]].range
    opened, folded = arm.joints[arm.index["elbow_flex"]].range
    folded = min(folded, high - d.crank_min)
    # B's direction is lift - flexion + its initial angle from horizontal.
    initial = 90 - d.phase
    if not (-90 <= low <= high <= 180 and high - opened + initial <= 180):
        raise ValueError("B sweep beyond the upper half and lower right quadrant")
    lowest = max(low - folded, d.crank_min) + initial
    angle = math.radians(max(-90, min(0, lowest)))
    x, z = d.crank * math.cos(angle), d.crank * math.sin(angle)
    w = arm.arm.turret_width / 2
    cx, cz = L.fillet_centre
    cap = L.side_half
    # Below horizontal both x and z decrease as B approaches straight down.
    # Bound the neck by the straight edge plus the chord over its concave arc.
    scale = cap / math.hypot(cx, cz)
    dx, dz = cx * scale - w, cz * (scale - 1)
    u = min(1, max(0, ((x - w) * dx + (z - cz) * dz) / (dx * dx + dz * dz)))
    outline = min(
        d.crank - cap,
        math.hypot(max(x - w, 0), max(z - cz, 0)),
        math.hypot(x - w - u * dx, z - cz - u * dz),
    )
    pins = [s for s in crank if s.name.startswith("pin1_")]

    def round_gap(radius: float, y: float, length: float) -> float:
        """A ring on the B pin, centred |y| out, against the side plate."""
        axial = max(side - y, y - side - L.tb) - length / 2
        radial = outline - radius
        if max(axial, radial) <= 0:
            return max(axial, radial)
        return math.hypot(max(axial, 0), max(radial, 0))

    def pin_gap(s: Solid) -> float:
        radius, _, length = s._round
        return round_gap(radius, abs(s.at[1]), length)

    motor = c.motors["gim8108"]
    assert motor.housing and motor.housing_holes and motor.boss
    screw = c.bolts["m3"]
    motor_radius = (
        max(motor.housing[0], motor.boss[0], motor.housing_holes.circle + screw.head[0])
        / 2
    )
    # One inside radius (one thickness) above the base the bend starts.
    bend = arm.arm.shoulder_height - L.base_z - 2 * L.tb
    inner = min(side - L.tb, side - screw.head[1], L.lift_face, -L.elbow_face)
    # The bridge turns under the motor screw heads, well above the bend.
    reach = max(math.hypot(*p) for p in hubs.bridge_points(arm))
    if max(p.hx for p in bridge) + reach >= bend:
        raise ValueError("bridge standoffs reach the turret bend")
    heads = min(side - screw.head[1], L.lift_face, -L.elbow_face)
    eye = c.rod_ends["pos6"]
    nut = c.bolts[eye.thread]
    # Enclose tube, stems and jam nuts in a capsule on the B centreline.
    # Its radial minimum is at the pin until the rod points back towards
    # the pivot, then at the perpendicular foot on the rod.
    radius = max(d.rod[0] / 2, nut.nut[0] / math.sqrt(3))
    nearest = d.crank * math.cos(math.radians(max(0, folded - initial - 90)))
    y = max(abs(L.outer_rod_y), L.fork_planes[1])
    # Below horizontal, x is least at the pin or at the crossing of z=0.
    # The rod cannot point down and left. At a crossing x >= nearest.
    # Enclose the blend in a rectangle to its tangency with the cap.
    neck_x = min(x, nearest)
    lateral = min(nearest - cap, neck_x - cx * scale, -cz * scale)
    gaps = {
        "B pin to turret side": min(map(pin_gap, pins)),
        "B eye to turret side": round_gap(
            eye.housing_outer / 2, abs(L.outer_rod_y), eye.ball_width
        ),
        "B end to turret bend": bend + z - eye.housing_outer / 2,
        "B end to motor and screws": d.crank - eye.housing_outer / 2 - motor_radius,
        "B rod to turret side": math.hypot(max(0, lateral), max(0, side - y)) - radius,
        "B rod to turret bend": min(neck_x - w, bend) - radius,
        "B rod to motor and screws": nearest - motor_radius - radius,
        "A rod to shoulder mounts": inner - max(abs(r.y) + r.hy for r in inner_rod),
        "bridge to shoulder mounts": heads - max(p.hy for p in bridge),
    }
    return {name: value * 1000 for name, value in gaps.items()}


def _pinch_radius(arm: Arm, s: Solid) -> float:
    """Enclose each transverse yoke bolt, head and nut through full roll."""
    if arm.hollow and s.name.startswith("yoke_hardware") and s.axis == "y":
        return math.hypot(abs(s.at[1]) + s._round[2] / 2, abs(s.at[2]) + s.size[0])
    return 0.0


def _solid_envelope(
    s: Solid,
    angle: np.ndarray,
    origin: float = 0,
    offset: float = 0,
    roll: bool = False,
) -> Envelope:
    x, y, z = s.at
    z += offset
    if s.shape == "box":
        hx, hy, hz = (v / 2 for v in s.size)
        if roll:
            hy = hz = math.hypot(abs(y) + hy, abs(z - offset) + hz)
            y, z = 0, offset
    else:
        hx = hy = hz = s.size[0]
        half = s._round[2] / 2
        if s.axis == "x":
            hx = half
        elif s.axis == "y":
            hy = half
        else:
            hz = half
    return Envelope(
        origin + x * np.cos(angle) - z * np.sin(angle),
        x * np.sin(angle) + z * np.cos(angle),
        angle,
        y,
        hx,
        hy,
        hz,
        s.shape != "box" and s.axis == "y",
    )


@dataclass(frozen=True)
class RearPack:
    """Full-roll envelope behind the fork. Lengths in metres."""

    setback: float
    length: float
    radius: float
    below: bool = False
    steps: tuple[tuple[float, float], ...] = ()  # axial offset and radius

    @classmethod
    def configured(cls, arm: Arm):
        if not arm.bank.enabled:
            return None
        return arm.bank_model.pack

    def sections(self):
        """Bound the rod sweep with the coaxial cylinders of successive parts."""
        if not self.steps:
            yield self
            return
        for i, (start, radius) in enumerate(self.steps):
            end = self.steps[i + 1][0] if i + 1 < len(self.steps) else self.length
            yield RearPack(self.setback + start, end - start, radius, self.below)

    def fork_gap(self, arm: Arm):
        """Axial separation from the rearmost fork hardware, mm."""

        def rear(s):
            if s.shape == "box":
                return s.at[0] - s.size[0] / 2
            return s.at[0] - (s._round[2] / 2 if s.axis == "x" else s.size[0])

        fork = min(rear(s) for s in parts.solids(arm, arm.links["elbow_hub"]))
        return (self.setback + fork) * 1000

    def envelope(self, arm: Arm):
        return (
            "bank",
            complex(
                -self.setback - self.length / 2,
                (-1 if self.below else 1) * arm.links["elbow_hub"].end[2],
            ),
            self.length / 2,
            self.radius,
        )


def sweep(
    arm: Arm, step: float = 0.25, *, lift: float = 90, pack: RearPack | None = None
) -> dict[str, float]:
    """Gaps in mm over permitted flexion at this lift, plus full mount bounds."""
    # The bank is screened separately over its entire stroke below.
    linkage = replace(arm, bank=replace(arm.bank, enabled=False))
    bodies, hinges = parts.assembly(linkage, closed=True)
    lo, hi = arm.joints[arm.index["elbow_flex"]].range
    hi = min(hi, lift - arm.drive.crank_min)
    if hi < lo:
        raise ValueError("no permitted flexion at this lift")
    q = np.radians(np.linspace(lo, hi, math.ceil((hi - lo) / step) + 1))
    still = np.zeros_like(q)
    span = arm.links["upper_arm"].length
    height = arm.links["elbow_hub"].end[2]
    L = hubs.layout(arm)
    c = catalog.load()
    gaps: dict[str, float] = {}

    def check(label: str, a: Envelope, b: Envelope) -> None:
        gaps[label] = min(gaps.get(label, math.inf), a.gap(b) * 1000)

    upper = {
        s.name: _solid_envelope(s, still)
        for s in bodies["upper_arm"]
        if "hardware" not in s.name
    }
    fixed = [upper[n] for n in ("tube", "shoulder_plate+", "elbow_ear+")]
    crank = bodies.get("elbow_flex_crank", [])
    # Bound the standoffs through both plates, including any proud heads.
    bolt = c.bolts["m6_csk"]
    head_d, head_h = (0.0, 0.0) if bolt.sunk else bolt.head
    bridge = []
    for s in crank:
        if s.name.startswith("bridge"):
            post = _solid_envelope(s, -q)
            radius = max(post.hx, head_d / 2)
            reach = post.hy + L.t + head_h
            bridge.append(Envelope(post.x, post.z, -q, 0, radius, reach, radius))
    lift_members = [
        upper[n]
        for n in (
            "tube",
            "shoulder_plate+",
            "shoulder_strap+",
            "shoulder_strap-",
        )
    ]
    for post in bridge:
        # Each post spans the arm. Use the distance to the nearest point
        # on the box so the diagonal past a rear corner is measured too.
        for member in lift_members:
            distance = np.hypot(
                np.maximum(abs(post.x - member.x) - member.hx, 0),
                np.maximum(abs(post.z - member.z) - member.hz, 0),
            )
            gap = float(distance.min()) - post.hx
            gaps["bridge to lift"] = min(
                gaps.get("bridge to lift", math.inf), gap * 1000
            )
    # Rod paths are mirrored. Project each end and every asymmetric
    # fastener separately so a longer head on either side counts.
    ends = []
    for name, end in upper.items():
        if name.startswith("elbow_retainer"):
            # The clip can turn in its groove. Sweep the full lug circle.
            radius = c.elbow_clip.groove / 2 + c.elbow_clip.lug
            end = replace(
                end, x=span + still, z=still, hx=radius, hz=radius, round=True
            )
        elif not name.startswith(
            ("elbow_axle", "elbow_groove", "elbow_land", "elbow_shim", "elbow_inner")
        ):
            continue
        ends.append(replace(end, y=abs(end.y)))
    core_hardware = [
        _solid_envelope(s, -q, span)
        for s in bodies["elbow_hub"]
        if s.name.startswith("fork_core") and s.name.endswith("_head")
    ]
    elbow_clamps = [
        replace(_solid_envelope(s, still), y=abs(s.at[1]))
        for s in bodies["upper_arm"]
        if s.name.startswith("elbow_hardware")
        and s.name.endswith(("_head", "_nut", "_bolt"))
    ]
    core = []
    for s in bodies["elbow_hub"]:
        if not (s.name.startswith("fork_roll_") or s.name.endswith("_support")):
            continue
        env = _solid_envelope(s, -q, span)
        if (
            arm.inner_drive
            and s.name.startswith("fork_roll_")
            and not s.name.startswith(
                ("fork_roll_race", "fork_roll_front", "fork_roll_back")
            )
        ):
            env = replace(env, hz=env.hz + arm.compact.travel, round=False)
        core.append(env)
    ear = next(s.sheet for s in bodies["upper_arm"] if s.name == "elbow_ear+")
    assert ear
    polygon = [ear.to_plane(p) for p in ear.sheet.outline]
    # A bounding box adds corners outside the round boss. Project the
    # circumscribed ear polygon onto the fork's vertical axis at each fold.
    # Its highest point bounds the whole ear, including the tangent arcs.
    sine, cosine = np.sin(q), np.cos(q)
    ear_top = np.maximum.reduce([(x - span) * sine + z * cosine for x, z in polygon])
    for element in core:
        bottom = (element.x - span) * sine + element.z * cosine - element.hz
        gap = max(element.gap(upper["elbow_ear+"]), float((bottom - ear_top).min()))
        key = "core to upper arm"
        gaps[key] = min(gaps.get(key, math.inf), gap * 1000)
        for member in fixed[:-1] + elbow_clamps:
            check(key, element, member)
    for sleeve in bodies["elbow_hub"]:
        if sleeve.name.endswith("_cross"):
            tie = _solid_envelope(sleeve, -q, span)
            for element in core:
                check("fork sleeve to core", tie, element)
            # Check each circular tie against the same polygon.
            distances = []
            inside = np.zeros_like(q, dtype=bool)
            for (x, z), (u, v) in zip(polygon, polygon[1:] + polygon[:1], strict=True):
                dx, dz = u - x, v - z
                t = np.clip(
                    ((tie.x - x) * dx + (tie.z - z) * dz) / (dx * dx + dz * dz), 0, 1
                )
                distances.append(np.hypot(tie.x - x - t * dx, tie.z - z - t * dz))
                if dz:
                    inside ^= ((z > tie.z) != (v > tie.z)) & (
                        tie.x < x + (tie.z - z) * dx / dz
                    )
            signed = np.where(inside, -1, 1) * np.minimum.reduce(distances)
            gaps["tie to fixed ear"] = min(
                gaps.get("tie to fixed ear", math.inf),
                1000 * (float(signed.min()) - tie.hx),
            )
            for obstacle in fixed[:-1] + elbow_clamps:
                check("fork sleeve to upper arm", tie, obstacle)
    # The ears overlap in side view. Check the stationary clamp hardware
    # against the moving perimeter. Bound each fillet by its full circle.
    gaps["fork to fixed ear"] = (L.fork_inner - L.outer - L.t) * 1000
    for segment in hubs.fork_sheet(arm, L).segments():
        if segment[0] == "line":
            _, (x0, z0), (x1, z1) = segment
            x, z = (x0 + x1) / 2, (z0 + z1) / 2
            r = math.hypot(x1 - x0, z1 - z0) / 2
            edge = Envelope(
                span + x * np.cos(q) + z * np.sin(q),
                z * np.cos(q) - x * np.sin(q),
                math.atan2(z1 - z0, x1 - x0) - q,
                L.fork_inner + L.t / 2,
                r,
                L.t / 2,
                0,
            )
        else:
            _, (x, z), r, *_ = segment
            edge = Envelope(
                span + x * np.cos(q) + z * np.sin(q),
                z * np.cos(q) - x * np.sin(q),
                still,
                L.fork_inner + L.t / 2,
                r,
                L.t / 2,
                r,
            )
        for clamp in elbow_clamps:
            check("fork to elbow clamp", edge, clamp)
    # Rotate the turret into the upper-arm frame. Include the yoke at any roll.
    base = next(s for s in bodies["turret"] if s.name == "base")
    turret_angle = still - math.radians(lift)
    floor = _solid_envelope(base, turret_angle, offset=-arm.arm.shoulder_height)
    pan = next(
        s
        for s in bodies["turret"]
        if s.axis == "z" and s.shape == "cylinder" and "boss" not in s.name
    )
    pan_box = _solid_envelope(pan, turret_angle, offset=-arm.arm.shoulder_height)
    # Lowered, the upper arm itself reaches the base plate and the pan motor.
    for member in lift_members:
        check(f"upper arm to turret base at {lift:g}° lift", member, floor)
        check(f"upper arm to pan at {lift:g}° lift", member, pan_box)
    forearm = []
    for s in bodies["forearm"]:
        if "hardware" in s.name:
            radius = _pinch_radius(arm, s)
            if not radius:
                continue
            s = replace(
                s,
                shape="cylinder",
                axis="x",
                size=(radius, 2 * s.size[0], 0),
                at=(s.at[0], 0, 0),
            )
        # Include eccentric spring and reader parts in the swept cage.
        if (
            arm.inner_drive
            and s.name.startswith("socket_")
            and (s.shape == "box" or s.axis != "x" or s.at[1:] != (0, 0))
        ):
            radius = (
                hubs.roll_belt(arm).large
                if s.name == "socket_driven"
                else arm.compact.rim
            )
            length = s.size[0] if s.shape == "box" else 2 * s.size[0]
            if s.axis == "x" and s.shape != "box":
                length = s._round[2]
            s = replace(
                s,
                shape="cylinder",
                axis="x",
                size=(radius, length, 0),
                at=(s.at[0], 0, 0),
            )
        env = _solid_envelope(s, -q, span, height, True)
        if s.material == "motor":
            extra = arm.arm.servo_reserve / 2
            env = replace(
                env,
                x=env.x - extra * np.cos(q),
                z=env.z + extra * np.sin(q),
                hx=env.hx + extra,
                hy=env.hy + arm.arm.servo_reserve,
                hz=env.hz + arm.arm.servo_reserve,
            )
        forearm.append(("forearm", env))
        category = "servo" if s.material == "motor" else "forearm"
        for member in fixed:
            check(category + " to upper arm", env, member)
        for post in bridge:
            check("forearm to bridge", env, post)
        check(f"forearm to turret base at {lift:g}° lift", env, floor)
        pan_gap = env.gap(pan_box)
        if s.sheet and s.sheet.sheet.name == "yoke_ear":
            # A square end can overstate the reach near full fold.
            # The actual semicircular tip, at any roll, fits in a sphere
            # about the wrist axis. Bound the stem and tip together by a
            # capsule from the proximal end to that axis. Project onto
            # world X, where the pan housing ends at its radius.
            theta = math.radians(lift)
            cos_e = np.cos(theta - q)
            centre = env.x * math.cos(theta) - env.z * math.sin(theta)
            wrist = s.sheet.origin[0]
            tip = centre + (wrist - s.at[0]) * cos_e
            stem = centre - env.hx * cos_e
            lateral = np.minimum(tip, stem) - env.hz - pan_box.hx
            pan_gap = max(pan_gap, float(lateral.min()))
        key = f"forearm to pan at {lift:g}° lift"
        gaps[key] = min(gaps.get(key, math.inf), pan_gap * 1000)
        if s.material == "motor":
            check(
                "servo to forearm tube",
                _solid_envelope(s, still),
                _solid_envelope(bodies["forearm"][0], still),
            )
    pack = pack or RearPack.configured(arm)
    if pack:
        gaps["bank to fork axial"] = pack.fork_gap(arm)
        for section in pack.sections():
            _, centre, half, radius = section.envelope(arm)
            xy = span + centre * np.exp(-1j * q)
            bank = Envelope(xy.real, xy.imag, -q, 0, half, radius, radius)
            for member in fixed:
                check("bank to upper arm", bank, member)
            for post in bridge:
                check("bank to bridge", bank, post)
            forearm.append(("bank", bank))
    if not arm.linkage_reference:
        from robot.arm.capstan import sweep as drive_gaps

        return gaps | drive_gaps(arm, pack)
    # The cranks turn with the forearm's elevation, lift minus flexion.
    # Bound every arc by its full circle and check both ends of each line.
    lo_e = arm.drive.crank_min
    hi_e = arm.joints[arm.index["shoulder_lift"]].range[1] - lo

    def lowest(v: tuple[float, float]) -> float:
        r, t = math.hypot(*v), math.degrees(math.atan2(v[1], v[0]))
        z = [r * math.sin(math.radians(t + e)) for e in (lo_e, hi_e)]
        if (-90 - t - lo_e) % 360 <= hi_e - lo_e:
            z.append(-r)
        return min(z)

    edge = -min(
        lowest(s[1]) - s[2] if s[0] == "arc" else min(lowest(s[1]), lowest(s[2]))
        for plate in (hubs.crank_sheet(arm, L), hubs.ring_sheet(arm, L))
        for s in plate.segments()
    )
    gaps["crank to base"] = (arm.arm.shoulder_height - L.base_z - L.tb - edge) * 1000
    # The A eye can hang lower than either crank plate at maximum lift.
    # Bound both it and the standoffs against the top plane of the U.
    height_above_base = arm.arm.shoulder_height - L.base_z - L.tb
    gaps["A eye to base"] = 1000 * (
        height_above_base
        + lowest(arm.drive.pins[0])
        - c.rod_ends["pos6"].housing_outer / 2
    )
    gaps["bridge to base"] = 1000 * (
        height_above_base
        + min(map(lowest, hubs.bridge_points(arm)))
        - max(p.hx for p in bridge)
    )
    # The rods mirror across the arm, a stack off either plate in y whatever
    # its outline, so the +y side stands for both. Allow for the larger of
    # the positive side journal and negative side boss extension.
    rods = []
    fork = bodies["elbow_hub"]
    # Check the actual shanks, heads, nuts and supports against either
    # mirrored rod path. Project the hardware onto the positive side.
    clamps = [
        replace(_solid_envelope(s, still), y=abs(s.at[1]))
        for s in bodies["upper_arm"]
        if s.name.startswith("shoulder_hardware")
    ]
    for member in clamps:
        for post in bridge:
            check("bridge to clamp", post, member)
        for s in crank:
            if s.name.startswith("pin0_1"):
                check("A pin to clamp", _solid_envelope(s, -q), member)
    for s in crank:
        if s.name.startswith("pin0_1"):
            for member in fixed:
                check("A pin to lift", _solid_envelope(s, -q), member)
    plate = _solid_envelope(next(s for s in crank if s.name == "ring"), -q)

    # Work in the fork frame for the drive. Only the crank ball moves
    # laterally in this frame. Allow the full float at either end fitting.
    float_y = hubs.elbow_stack(arm).thin_play / 2
    for h in hinges:
        if h.parent != "elbow_flex_crank" or h.at[1] < 0:
            continue
        px, y, pz = h.at
        x, z = px * np.cos(q) + pz * np.sin(q), pz * np.cos(q) - px * np.sin(q)
        chain = []
        for s in bodies[h.child]:
            b = _solid_envelope(s, still)
            rod = Envelope(x + b.x, z, still, y + b.y, b.hx, b.hy, b.hz, b.round)
            # CAD draws the tube parallel to the arm. Bound its full lateral
            # drift between the actual ball planes, including at dead centre.
            relative = replace(rod, hy=rod.hy + float_y)
            if s.name == "rod":
                fork_y = L.fork_planes[len(rods)]
                # A straight rod lies between its ball centres. Bound the
                # union for both float limits without translating the fork
                # end a second time relative to the mount.
                lo, hi = min(fork_y, y - float_y), max(fork_y, y + float_y)
                relative = replace(rod, y=(lo + hi) / 2, hy=rod.hy + (hi - lo) / 2)
                dy = fork_y - y
                rod = replace(rod, y=rod.y + dy / 2, hy=rod.hy + abs(dy) / 2)
            chain.append(rod)
            for end in ends:
                check(f"rod {'AB'[len(rods)]} to elbow pin", rod, end)
            for head in core_hardware:
                check("rod to core screw", rod, head)
            check(f"rod to turret base at {lift:g}° lift", rod, floor)
            for element in core:
                check("rod to roll mount", rod, element)
                check("rod to roll mount with float", relative, element)
            for kind, target in forearm:
                # Closest point of the rod box to the forearm axis in
                # the normal plane. The full-roll envelope is circular,
                # not a square with material in the corners.
                dy = max(abs(rod.y) - rod.hy, 0)
                dz = np.maximum(
                    abs((rod.x - target.x) * np.sin(q) + (rod.z - target.z) * np.cos(q))
                    - rod.hx * np.abs(np.sin(q))
                    - rod.hz * np.abs(np.cos(q)),
                    0,
                )
                radial = float(np.hypot(dy, dz).min()) - target.hz
                gap = max(rod.gap(target), radial)
                label = "rod to " + kind
                if kind == "bank" and dy < target.hz:
                    # At the nearest rod face the cylinder has half-chord h.
                    # Towards its centre that chord grows at most dy/h per
                    # lateral metre (tangent bound). Project the side-view
                    # separation onto this tangent's normal to bound 3D gap.
                    chord = math.sqrt(target.hz**2 - dy**2)
                    side = rod.gap(replace(target, hz=chord))
                    if side > 0:
                        gap = max(gap, side * chord / target.hz)
                gaps[label] = min(gaps.get(label, math.inf), gap * 1000)
            for post in bridge:
                check("rod to bridge", rod, post)
            for member in clamps:
                check("rod to clamp", rod, member)
            for member in fixed:
                check("rod to upper arm", rod, member)
            # The journal is circular. Distance to the nearest point of
            # the moving side-view rectangle, limited to the rod segment.
            radial = np.hypot(
                np.maximum(abs(rod.x) - b.hx, 0), np.maximum(abs(z) - b.hz, 0)
            )
            gap = (
                float(radial.min())
                - max(hubs.DISC, c.bearings[hubs.RING_BEARING].bore) / 2
            )
            gaps["rod to spool"] = min(gaps.get("rod to spool", math.inf), 1000 * gap)
            check("rod to plate", rod, plate)
            # Fold both fork ends onto the positive rod plane. The exposed
            # thread extends past the nut and farther than the opposite head.
            other = 1 - len(rods)
            for body, origin, prefix in (
                (crank, 0, f"pin{other}_1"),
                (fork, span, f"fork_pin{other}_"),
            ):
                for part in body:
                    if part.name.startswith(prefix):
                        obstacle = replace(
                            _solid_envelope(part, -q, origin), y=abs(part.at[1])
                        )
                        check("rod to opposite pins", rod, obstacle)
        rods.append(chain)
    # Bound lateral motion of the entire rod by that of its fork end.
    # This assumes the shaft stays centred and ignores bearing internal play.
    travel = float_y * 1000
    gaps["rod to elbow pin"] = min(
        gaps["rod A to elbow pin"], gaps["rod B to elbow pin"]
    )
    for label in ("rod A to elbow pin", "rod B to elbow pin", "fork to fixed ear"):
        gaps[label + " with float"] = gaps[label] - travel
    # The two stock disc stacks put the sides at slightly different
    # distances. A closer side helps the outboard heads but hurts the rods.
    for s in bodies["turret"]:
        if s.name.startswith("side"):
            side = abs(s.at[1]) - s.size[1] / 2
            for label, gap in _mount_gaps(arm, L, side, crank, bridge, rods[0]).items():
                gaps[label] = min(gaps.get(label, math.inf), gap)
    for a in rods[0]:
        for b in rods[1]:
            check("A to B", a, b)
    return gaps


def balance_gaps(arm: Arm, step: float = 1.0) -> dict[str, float]:
    """Prototype screen, mm. Sample permitted joint pairs at three slide heights.
    Complex numbers below are x + i*z in the shoulder plane.
    """
    from robot.arm.balance import slides

    b, d, L, c = arm.balance, arm.drive, hubs.layout(arm), catalog.load()

    def grid(name: str) -> np.ndarray:
        lo, hi = arm.joints[arm.index[name]].range
        return np.linspace(lo, hi, math.ceil((hi - lo) / step) + 1)

    lift, fold = np.meshgrid(grid("shoulder_lift"), grid("elbow_flex"))
    keep = lift - fold >= d.crank_min
    crank = np.deg2rad((lift - fold)[keep])
    lift = np.deg2rad(lift[keep])
    rotation = np.exp(1j * crank)
    posts = [complex(x, z) * rotation for x, z in hubs.bridge_points(arm)]
    bridge_r = c.standoffs["m6"].outer / 2
    pin = c.shoulder_bolts["s6"]
    eye = c.rod_ends["pos6"]
    head = L.ring_y - sum(d.crank_stacks[0]) - eye.ball_width - pin.head[1]
    gaps = {}
    cable = b.cable_radius
    drive = c.adjuster
    bottom = hubs.balance_mount(arm).screw_bottom
    screw_top = bottom + b.screw_length
    for name, slide, q in zip(
        ("lift", "crank"), slides(arm), (lift, crank), strict=True
    ):
        lane = abs(slide.spring.lane)
        gaps[name + " line to A head"] = head - lane - cable
        gaps[name + " line to strap"] = lane - L.outer - L.t - cable
        if name == "crank":
            gaps["crank line to shoulder screw tip"] = (
                lane - L.outer - L.shoulder.engagement(L.outer) - cable
            )
        # Place the narrow towers in the same transverse gap as the lines.
        # Only the motor boxes at the foot extend into the rod planes.
        width = max(b.beam_width, drive.guide_width, drive.diameter, L.t) / 2
        cheek = hubs.carriage(arm, slide.spring.lane, 0)
        inside = abs(cheek.centre[1]) - cheek.size[1] / 2
        gaps[name + " cheek to tube"] = inside - L.outer
        gaps[name + " cheek to spring"] = (
            math.hypot(
                drive.guide_width / 2, max(0, b.spring_back + cheek.sheet.bounds[0][0])
            )
            - slide.spring.outer / 2
        )
        gaps[name + " cheek to rail ties"] = (
            min(slide.limits[0] - b.rail_ties[0], b.rail_ties[1] - slide.limits[1])
            - cheek.size[2] / 2
            - c.bolts["m4"].diameter / 2
        )
        gaps[name + " tower to tube"] = lane - width - L.outer
        gaps[name + " tower to A rod"] = abs(L.rod_y) - d.rod[0] / 2 - width - lane
        gaps[name + " spring to web"] = (
            lane - c.sheets[arm.arm.web_sheet].thickness - slide.spring.outer / 2
        )
        gaps[name + " spring to guide"] = (
            b.spring_back
            - b.rear
            - b.guide_offset
            - (drive.guide_width + slide.spring.outer) / 2
        )
        # Signed distance from the forward top corner to the common tangent.
        # The cable is closest with the front carriage at its lower stop.
        slide.height = slide.limits[0]
        alpha = slide.pull(0).transfer
        for part, x in (
            ("screw", b.rear - drive.diameter / 2),
            ("guide", b.rear + b.guide_offset - drive.guide_width / 2),
        ):
            gaps[name + " transfer to " + part] = (
                b.pulley
                - cable
                + (x - b.pulley) * math.cos(alpha)
                + (slide.height - screw_top) * math.sin(alpha)
            )
        angles, indices = np.unique(q, return_inverse=True)
        slide.height = slide.limits[1]
        # The wider coils sit aft of the moving tower. Bound the vertical
        # segment up to its highest eye at each pose, including all lower
        # slide positions. Project onto the upper arm's in-plane normal.
        top = slide.bottom + np.array([slide.pull(angle).length for angle in angles])
        gaps[name + " spring to return"] = b.return_height - b.pulley - top.max()
        normal = np.exp(-1j * lift)
        low = complex(-b.spring_back, slide.bottom)
        high = -b.spring_back + 1j * top[indices]
        near, far = (low * normal).imag, (high * normal).imag

        for member, axis, transverse, radius, overhang in (
            ("tube", 0j, 0, L.outer, -L.shoulder.start),
            ("A rod", complex(*d.pins[0]) * rotation, abs(L.rod_y), d.rod[0] / 2, 0),
        ):
            # Enclose the vertical segment by a rectangle in link coordinates.
            offset = (axis * normal).imag
            distance = np.maximum(
                0,
                np.maximum(
                    np.minimum(near, far) - offset, offset - np.maximum(near, far)
                ),
            )
            behind = np.maximum(
                0,
                (axis * normal).real
                - overhang
                - np.maximum((low * normal).real, (high * normal).real),
            )
            left = axis.real + np.minimum(
                -overhang * normal.real, arm.links["upper_arm"].length * normal.real
            )
            separation = np.maximum(
                np.hypot(distance, behind), left + b.spring_back
            ).min()
            gaps[f"{name} spring to {member}"] = (
                np.hypot(separation, lane - transverse)
                - radius
                - slide.spring.outer / 2
            )

        bridge, plate = math.inf, math.inf
        for height in (*slide.limits, arm.arm.post):
            slide.height = height
            pulls = [slide.pull(angle) for angle in angles]
            start = np.array([complex(p.x, p.z) for p in pulls])
            normal = np.exp(1j * np.array([p.tangent for p in pulls]))
            # Each bridge crosses both lanes. Distance to the forward ray
            # bounds distance to the finite segment up to the pulley.
            for post in posts:
                offset = (start[indices] - post) * normal[indices].conj()
                gap = np.hypot(offset.real, np.maximum(0, offset.imag)).min()
                bridge = min(bridge, gap - bridge_r - cable)
            if name == "lift":
                # Separate the whole convex plate from the line or the
                # half-plane beyond its start, whichever gives more room.
                vertices = np.array(
                    [complex(*p) for p in hubs.plate_sheet(arm, L).outline]
                )
                local = (
                    (slide.radius - vertices[:, None])
                    * np.exp(1j * angles)
                    * normal.conj()
                )
                gap = np.maximum(local.real.min(axis=0), local.imag.min(axis=0))
                plate = min(plate, gap.min() - cable)
        gaps[name + " line to bridge"] = bridge
        if name == "lift":
            gaps["lift line to journal plate"] = plate
        else:
            # The long eye pin from the crank to the cable spans the A rod.
            ray = np.exp(1j * lift)
            rod = complex(*d.pins[0]) * rotation
            delta = (start[indices] - rod) * ray.conj()
            gaps["crank eye to A rod"] = (
                np.hypot(delta.imag, np.minimum(delta.real, 0)).min()
                - eye.housing_outer / 2
                - c.bolts["m3"].diameter / 2
            )
    # Project the motor's upper front corner onto the normal at maximum lift.
    high = lift.max()
    gaps["stepper to rod sweep"] = (
        (b.rear - drive.motor[0] / 2) * math.sin(high)
        + bottom * math.cos(high)
        - d.crank
        - eye.housing_outer / 2
    )
    gaps["stepper to guide"] = b.guide_offset - (drive.motor[0] + drive.guide_width) / 2
    if not arm.linkage_reference:
        gaps = {
            k: v
            for k, v in gaps.items()
            if not any(s in k for s in ("crank", "rod", "A head", "bridge"))
        }
    return {k: float(v) * 1000 for k, v in gaps.items()}


def lift_tab_gap(arm: Arm, lift: float) -> float:
    """Lowered arm: signed gap (mm) from the rounded strap to the U's top
    front corner. The nearest point can fall on the straight or the end cap.
    """
    L = hubs.layout(arm)
    angle = math.radians(lift)
    corner = complex(
        arm.arm.turret_width / 2, L.base_z + L.tb - arm.arm.shoulder_height
    )
    relative = corner * complex(math.cos(angle), -math.sin(angle))
    along = min(max(relative.real, L.shoulder.stations[0]), arm.balance.lift_eye)
    return 1000 * (abs(relative - along) - arm.arm.edge)


def transfer_gap(arm: Arm, lift: float, fold: float, height: float) -> float:
    """Signed separating-axis gap in mm to forearm servos at zero roll.
    Both slides at the specified height, joint angles in degrees. The cable
    is a narrow box along the common tangent between the two sheaves.
    """
    from robot.arm.balance import slides

    b = arm.balance
    crank = math.radians(lift - fold)
    elbow = arm.links["upper_arm"].length * np.exp(1j * math.radians(lift))
    offset = arm.links["elbow_hub"].end[2]
    gaps = []
    forearm = parts.primitives(parts.solids(arm, arm.links["forearm"]))
    for slide in slides(arm):
        slide.command(height)
        slide.height = slide.target
        alpha = slide.pull(0).transfer
        first = complex(-b.pulley, slide.height) + b.pulley * np.exp(1j * alpha)
        span = complex(2 * b.pulley - b.spring_back, b.return_height - slide.height)
        centre = first + span / 2
        wire = Envelope(
            np.array(centre.real),
            np.array(centre.imag),
            np.array(np.angle(span)),
            slide.spring.lane,
            abs(span) / 2,
            b.cable_radius,
            b.cable_radius,
        )
        for motor in forearm:
            if motor.material != "motor":
                continue
            x, y, z = motor.at
            pos = elbow + complex(x, z + offset) * np.exp(1j * crank)
            body = Envelope(
                np.array(pos.real),
                np.array(pos.imag),
                np.array(crank),
                y,
                *(v / 2 for v in motor.size),
            )
            gaps.append(wire.gap(body))
    return min(gaps, default=math.inf) * 1000


def _roll_envelopes(arm: Arm) -> list[tuple[str, complex, float, float]]:
    """Centre in the fork frame, axial half-length, sweep radius or box half-height."""
    forearm = parts.primitives(parts.solids(arm, arm.links["forearm"]))
    motors = [s for s in forearm if s.material == "motor"]
    height = arm.links["elbow_hub"].end[2]
    envelopes = []
    if motors:
        left = min(s.at[0] - s.size[0] / 2 for s in motors)
        right = max(s.at[0] + s.size[0] / 2 for s in motors)
        # Point the wrist drums back toward the elbow.
        left -= arm.arm.servo_reserve

        radius = (
            max(
                math.hypot(abs(s.at[1]) + s.size[1] / 2, abs(s.at[2]) + s.size[2] / 2)
                for s in motors
            )
            + arm.arm.servo_reserve
        )
        envelopes.append(
            ("motor", complex((left + right) / 2, height), (right - left) / 2, radius)
        )
    yoke = next(s for s in forearm if s.sheet and s.sheet.sheet.name == "yoke_ear")
    radius = math.hypot(abs(yoke.at[1]) + yoke.size[1] / 2, yoke.size[2] / 2)
    radius = max(radius, max(_pinch_radius(arm, s) for s in forearm))
    envelopes.append(
        (
            "yoke",
            complex(yoke.at[0], height),
            yoke.size[0] / 2,
            radius,
        )
    )
    tube = forearm[0]
    envelopes.append(
        ("tube", complex(tube.at[0], height), tube.size[2] / 2, tube.size[0])
    )
    if arm.inner_drive:
        g = arm.compact
        # Include the rotating cassette behind the belt in fold and cable checks.
        bounds = []
        for s in forearm:
            if s.name.startswith("socket_"):
                width = (
                    s.size[0]
                    if s.shape == "box"
                    else s._round[2]
                    if s.axis == "x"
                    else 2 * s.size[0]
                )
                bounds.extend((s.at[0] - width / 2, s.at[0] + width / 2))
        left, right = min(bounds), max(bounds)
        envelopes.append(
            ("cassette", complex((left + right) / 2, height), (right - left) / 2, g.rim)
        )
    # Include the fork-mounted drive as a single non-rotating box.
    bounds = []
    for body in parts.solids(arm, arm.links["elbow_hub"]):
        if body.name.startswith("fork_roll"):
            x, _, z = body.at
            if body.shape == "box":
                dx, _, dz = body.size
            else:
                dx, dz = body._round[2], 2 * body.size[0]
            if arm.inner_drive:
                dz += 2 * arm.compact.travel
            bounds.extend(
                (complex(x - dx / 2, z - dz / 2), complex(x + dx / 2, z + dz / 2))
            )
    low = complex(min(p.real for p in bounds), min(p.imag for p in bounds))
    high = complex(max(p.real for p in bounds), max(p.imag for p in bounds))
    envelopes.append(
        ("drive", (low + high) / 2, (high - low).real / 2, (high - low).imag / 2)
    )
    return envelopes


def folded_gaps(
    arm: Arm,
    step: float = 1.0,
    slide_step: float = 0.005,
    *,
    guided: bool = True,
    pack: RearPack | None = None,
) -> dict[str, float]:
    """Sample lift × fold × independent slides to the simulated limits.

    Pan rotates both obstacles and arm together. The wrist centre is swept
    with a box enclosing all orientations through the transition, then
    vertical pitch, neutral rolls, any jaw opening. Disable for free motion.
    Distances are separating-axis lower bounds in mm, not closest points.
    """
    from robot.arm.balance import slides

    def grid(lo: float, hi: float, spacing: float) -> np.ndarray:
        return np.linspace(lo, hi, math.ceil((hi - lo) / spacing) + 1)

    up, fold = np.meshgrid(
        *(
            grid(*arm.joints[arm.index[key]].range, step)
            for key in ("shoulder_lift", "elbow_flex")
        )
    )
    valid = up - fold >= arm.drive.crank_min
    crank = np.deg2rad((up - fold)[valid])
    lift = np.deg2rad(up[valid])
    elbow = arm.links["upper_arm"].length * np.exp(1j * lift)
    rotation = np.exp(1j * crank)
    offset = arm.links["elbow_hub"].end[2]
    b = arm.balance
    still = np.zeros_like(crank)
    moving = []
    aligned = (fold[valid] >= arm.stops.hand_guide[1]) & guided
    envelopes = _roll_envelopes(arm)
    pack = pack or RearPack.configured(arm)
    if pack:
        envelopes.append(pack.envelope(arm))
    for name, location, half, radius in envelopes:
        centre = elbow + location * rotation
        depth = radius
        if name == "yoke":
            # Include the bolt ends at full roll. With roll centred the
            # transverse heads stay within the ear's vertical extent.
            ear = hubs.yoke_sheet(arm, hubs.layout(arm))
            depth = np.where(
                aligned,
                ear.bounds[1][1],
                radius if arm.hollow else radius + arm.arm.edge,
            )
        moving.append(
            (name, Envelope(centre.real, centre.imag, crank, 0, half, radius, depth))
        )
    wrist = elbow + complex(arm.links["forearm"].length, offset) * rotation
    reach = arm.links["hand"].length + arm.links["jaw"].length + arm.claw.width
    # Jaw travel is transverse. Bound the palm, pin ends and the carrier
    # diagonal about the pitch axle in the side view.
    carrier = arm.links["carrier"].parts[0].box
    assert carrier
    depth = max(
        math.hypot(carrier[0], carrier[2]) / 2,
        (arm.claw.housing[2] + arm.claw.cheek) / 2,
    )
    top = np.where(aligned, depth, reach)
    # Only fingers can approach the edge of the base. A single
    # full-depth carrier box down to the fingertips overstates this reach.
    palm = np.where(aligned, arm.links["hand"].length + arm.claw.pivot, reach)
    # At neutral roll the cheek and housing widths span the palm.
    # Keep the separate finger envelope wide for any jaw opening.
    palm_half = max(
        carrier[1] / 2, arm.claw.housing[1] / 2, arm.claw.offset + arm.claw.pivot
    )
    hand = Envelope(
        wrist.real,
        wrist.imag - (palm - top) / 2,
        still,
        0,
        top,
        np.where(aligned, palm_half, reach),
        (palm + top) / 2,
    )
    fingers = Envelope(
        wrist.real,
        wrist.imag - reach / 2,
        still,
        0,
        np.where(aligned, arm.claw.width / 2, reach),
        reach,
        reach / 2,
    )
    moving.extend((("hand", hand), ("hand", fingers)))
    gaps = {}

    def check(
        label: str, centre: complex, half: float, radius: float, angle: float = 0.0
    ) -> None:
        obstacle = Envelope(
            np.full_like(still, centre.real),
            np.full_like(still, centre.imag),
            np.full_like(still, angle),
            0,
            half,
            arm.balance.spring_back,
            radius,
        )
        for name, member in moving:
            key = f"{name} to {label}"
            gaps[key] = min(gaps.get(key, math.inf), obstacle.gap(member) * 1000)

    # Bound all deck hardware, the whole web and the descending strand.
    mount = hubs.balance_mount(arm)
    layout = hubs.layout(arm)
    floor = layout.base_z - arm.arm.shoulder_height
    (xmin, _), (xmax, _) = mount.plate.bounds
    top = b.return_height + b.pulley
    check(
        "frame",
        complex(xmin / 2, (floor + top) / 2),
        -xmin / 2,
        (top - floor) / 2,
    )
    check(
        "deck",
        complex((xmin + xmax) / 2, floor - layout.t / 2),
        (xmax - xmin) / 2,
        layout.t / 2,
    )
    # Rotate each component within its own transverse lane.
    bodies, _ = parts.assembly(arm, closed=True, mounted=True)
    for body, angle, dz in (
        ("turret", still, -arm.arm.shoulder_height),
        ("upper_arm", lift, 0),
        ("elbow_flex_crank", crank, 0),
    ):
        for solid in bodies.get(body, ()):
            if body == "upper_arm" and not solid.name.startswith("shoulder_"):
                continue
            obstacle = _solid_envelope(solid, angle, offset=dz)
            for name, member in moving:
                key = f"{name} to shoulder"
                gaps[key] = min(gaps.get(key, math.inf), obstacle.gap(member) * 1000)
    check(
        "pan",
        complex(0, -arm.arm.shoulder_height / 2),
        max(catalog.load().motors["gim8108"].housing[0] / 2, xmax),
        arm.arm.shoulder_height / 2 + 2 * layout.t,
    )
    if arm.frame.pan_rise:
        check(
            "pedestal",
            complex(0, -arm.arm.shoulder_height - layout.t - arm.frame.pan_rise / 2),
            platform.radius(arm),
            arm.frame.pan_rise / 2,
        )
    check(
        "ground",
        complex(0, -arm.arm.shoulder_height - arm.frame.pan_rise - 1.5 * layout.t),
        platform.radius(arm) if arm.frame.pan_rise else arm.frame.base_half,
        layout.t / 2,
    )
    # Project both rod tubes onto the entire deck width, including the
    # forward corners. The end fittings are wider than the tubes.
    span = arm.links["upper_arm"].length
    deck = Envelope(
        np.full_like(still, (xmin + xmax) / 2),
        np.full_like(still, floor - layout.t / 2),
        still,
        0,
        (xmax - xmin) / 2,
        layout.t,
        layout.t / 2,
    )
    radius = catalog.load().rod_ends["pos6"].housing_outer / 2
    for i, pin in enumerate(arm.drive.pins if arm.linkage_reference else ()):
        centre = complex(*pin) * rotation + elbow / 2
        rod = Envelope(
            centre.real, centre.imag, lift, 0, span / 2 + radius, radius, radius
        )
        gaps[f"rod {i} to deck"] = 1000 * deck.gap(rod)
        gaps[f"hand to rod {i}"] = 1000 * min(rod.gap(hand), rod.gap(fingers))
    upper = Envelope(
        elbow.real / 2,
        elbow.imag / 2,
        lift,
        0,
        span / 2,
        layout.outer,
        layout.outer,
    )
    gaps["hand to upper arm"] = 1000 * min(upper.gap(hand), upper.gap(fingers))
    low, high = zip(*(s.limits for s in slides(arm)), strict=True)
    r = b.pulley
    for h in grid(min(low), max(high), slide_step):
        span = complex(2 * r - b.spring_back, b.return_height - h)
        mid = complex(-r, h) + span / 2 - 1j * r * span / abs(span)
        check("transfer", mid, abs(span) / 2, b.cable_radius, float(np.angle(span)))
    # Include the complete moving beam and front pulley at all heights.
    back = -hubs.carriage(arm, b.lift.lane, 0).sheet.bounds[0][0]
    check(
        "carriage",
        complex(-back / 2, (max(high) + min(low)) / 2),
        back / 2,
        (max(high) - min(low)) / 2 + max(r, b.beam_depth / 2),
    )
    return gaps


def roll_balance_gaps(
    arm: Arm, step: float = 1, *, pack: RearPack | None = None
) -> dict[str, float]:
    """Roll drive, tube, servo ring and yoke against both balance routes, mm.

    Sample lift and fold. Enclose *all* slide heights by the convex hull of
    the endpoint positions, inflated by the sheave radius. A line tangent
    to both sheaves stays inside this hull. Include the wings of the moving
    support, and the fixed hardware behind it. No synchronized slide motion.
    """
    from robot.arm.balance import slides

    b = arm.balance

    def angles(name: str):
        lo, hi = arm.joints[arm.index[name]].range
        return np.linspace(lo, hi, math.ceil((hi - lo) / step) + 1)

    lift, q = np.meshgrid(angles("shoulder_lift"), angles("elbow_flex"))
    keep = lift - q >= arm.drive.crank_min
    direction = np.exp(1j * np.radians((lift - q)[keep]))
    up = np.exp(1j * np.radians(lift[keep]))
    elbow = arm.links["upper_arm"].length * up
    envelopes = _roll_envelopes(arm)
    pack = pack or RearPack.configured(arm)
    if pack:
        envelopes.append(pack.envelope(arm))
    gaps = {}

    def screen(label, lane, points, pad=0.0, normal=None):
        for component, location, half, radius in envelopes:
            name = "" if component == "motor" else component + " "
            centre = elbow + location * direction
            side = 0 if component == "drive" else lane
            # Even a small lateral gap can have a large independent
            # separation in XZ. Use the full radius for that second bound.
            depth = radius if side >= radius else math.sqrt(radius**2 - side**2)
            axes = [direction, 1j * direction, 1, 1j]
            if normal is not None:
                axes.append(normal)
            best = side - radius if side >= radius else -math.inf
            for axis in axes:
                proj = direction * axis.conjugate()
                extent = half * abs(proj.real) + depth * abs(proj.imag) + pad
                dots = [((p - centre) * axis.conjugate()).real for p in points]
                best = np.maximum(
                    best,
                    np.maximum(np.minimum.reduce(dots), -np.maximum.reduce(dots))
                    - extent,
                )
            gaps[name + label] = float(best.min()) * 1000

    for label, slide, turn in zip(
        ("lift", "crank"), slides(arm), (up, direction), strict=True
    ):
        lane = abs(slide.spring.lane)
        low, high = slide.limits
        r = b.pulley
        front = complex(-r, high)
        lower = complex(-r, low)
        rear = complex(r - b.spring_back, b.return_height)
        normal = 1j * (rear - front) / abs(rear - front)
        eye = slide.radius * turn * np.exp(1j * slide.phase)
        # The eye is fixed at each pose. Only the pulley end can wander
        # by a whole radius. Bound every possible tangent endpoint.
        ends = [
            p + complex(i * r, j * r)
            for p, j in ((lower, -1), (front, 1))
            for i in (-1, 1)
        ]
        screen(label + " incoming", lane - b.cable_radius, [eye, *ends], b.cable_radius)
        screen(
            label + " diagonal",
            lane - b.cable_radius,
            [lower, front, rear],
            r + b.cable_radius,
            normal,
        )
        screen(
            label + " pulley", lane - b.beam_width / 2, [lower, front, rear], r, normal
        )
        start = -b.rear - b.guide_offset - slide.drive.guide_width / 2
        screen(
            label + " carriage",
            lane - b.beam_width / 2,
            [complex(x, z) for x in (start, -r) for z in (low, high)],
            max(b.beam_depth, slide.drive.nut_length) / 2,
        )
        screen(
            label + " spring",
            lane - slide.spring.outer / 2,
            [complex(-b.spring_back, z) for z in (slide.bottom, b.return_height)],
            slide.spring.outer / 2,
        )
        screen(
            label + " mast tip",
            lane - b.beam_width / 2,
            [rear, rear - b.support_gap - r],
            b.beam_depth / 2,
        )
    for s in hubs.balance_solids(arm, hubs.balance_mount(arm)):
        x, y, z = s.at
        z -= arm.arm.shoulder_height
        if s.shape == "box":
            a, w, h = (v / 2 for v in s.size)
        else:
            a, w, h = (
                s._round[2] / 2 if s.axis == axis else s.size[0] for axis in "xyz"
            )
        screen(
            s.name,
            max(0, abs(y) - w),
            [complex(x + i * a, z + j * h) for i in (-1, 1) for j in (-1, 1)],
        )
    return gaps


@dataclass(frozen=True)
class Approach:
    lift: float
    fold: float
    pitch: float
    radius: float
    base_gap: float


def vertical_grasp(arm: Arm, tip_height: float = 0.0, step: float = 0.1) -> Approach:
    """Closest closed vertical grasp on the outward branch, mounted arm.

    Solve lift exactly at each sampled fold. Check a conservative hand
    cylinder against the front of the powered base, at neutral roll. The
    table and nearby objects are not modelled. Lengths in metres.
    """
    pitch = arm.joints[arm.index["wrist_flex"]]
    _, lift_stop, fold_stop, crank_stop = stops.cushions(arm)
    lo, hi = fold_stop.commands
    q = np.linspace(lo, hi, math.ceil((hi - lo) / step) + 1)
    upper = arm.links["upper_arm"].length
    height = arm.links["elbow_hub"].end[2]
    wrist = upper + complex(arm.links["forearm"].length, height) * np.exp(
        -1j * np.radians(q)
    )
    shoulder = (
        arm.arm.shoulder_height
        + arm.frame.pan_rise
        + hubs.balance_mount(arm).plate.thickness
    )
    hand = arm.links["hand"].length + arm.claw_tip[0]
    dz = tip_height + hand - shoulder
    radius = np.sqrt(np.maximum(0, abs(wrist) ** 2 - dz**2))
    angle = np.degrees(np.angle((radius + 1j * dz) / wrist))
    bend = q - angle - 90
    # Include the turret's full width in the side view. At zero wrist
    # roll the closed jaws and palm fit inside the cheek half span.
    body = parts.assembly(arm, closed=True, mounted=True)[0]["turret"]
    nose = max(
        s.at[0] + (s.size[0] / 2 if s.shape == "box" else s.size[0]) for s in body
    )
    gap = (
        radius
        - max(nose, platform.radius(arm) if arm.frame.pan_rise else arm.frame.base_half)
        - max(arm.claw.offset + arm.claw.pivot, arm.claw.housing[1] / 2)
    )
    ok = (
        (angle >= lift_stop.commands[0])
        & (angle <= lift_stop.commands[1])
        & (angle - q >= crank_stop.commands[0])
        & (bend >= pitch.range[0])
        & (bend <= pitch.range[1])
        & (gap > 0)
    )
    if not ok.any():
        raise ValueError("no vertical approach in sampled range")
    i = int(np.argmin(np.where(ok, radius, np.inf)))
    return Approach(*(float(v[i]) for v in (angle, q, bend, radius, gap)))
