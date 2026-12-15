"""Conservative local linkage checks in the upper-arm frame.

Sweep flexion and enclose every roll position in the radius of the farthest
box corner. A positive separating-axis gap bounds separation from below.
This checks specific interference risks, not arbitrary self-collision.
"""

import math
from dataclasses import dataclass

import numpy as np

from robot.arm import catalog, hubs, parts
from robot.arm.solid import Solid
from robot.arm.spec import Arm


@dataclass(frozen=True)
class Envelope:
    """Oriented side-view rectangle with a fixed transverse interval."""

    x: np.ndarray
    z: np.ndarray
    angle: np.ndarray
    y: float
    hx: float
    hy: float
    hz: float

    def gap(self, other: "Envelope") -> float:
        axes = [np.full_like(self.angle, abs(self.y - other.y) - self.hy - other.hy)]
        for a, b in ((self, other), (other, self)):
            dx, dz = b.x - a.x, b.z - a.z
            c, s = np.cos(a.angle), np.sin(a.angle)
            u, v = abs(np.cos(b.angle - a.angle)), abs(np.sin(b.angle - a.angle))
            axes.extend(
                (
                    abs(dx * c + dz * s) - a.hx - b.hx * u - b.hz * v,
                    abs(dz * c - dx * s) - a.hz - b.hz * u - b.hx * v,
                )
            )
        return float(np.maximum.reduce(axes).min())


def sweep(arm: Arm, step: float = 0.25, *, lift: float = 90) -> dict[str, float]:
    """Minimum sampled separating gaps in mm. Lift in degrees, wrist straight."""
    bodies, hinges = parts.assembly(arm, closed=True)
    lo, hi = arm.joints[arm.index["elbow_flex"]].range
    q = np.radians(np.linspace(lo, hi, math.ceil((hi - lo) / step) + 1))
    still = np.zeros_like(q)
    span = arm.links["upper_arm"].length
    height = arm.links["elbow_hub"].end[2]
    L = hubs.layout(arm)
    c = catalog.load()
    gaps: dict[str, float] = {}

    def check(label: str, a: Envelope, b: Envelope) -> None:
        gaps[label] = min(gaps.get(label, math.inf), a.gap(b) * 1000)

    def box(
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
        )

    upper = {
        s.name: box(s, still) for s in bodies["upper_arm"] if "hardware" not in s.name
    }
    fixed = [
        upper[n] for n in ("tube", "shoulder_ear+", "tongue_blade", "tongue_strap+")
    ]
    crank = bodies["elbow_flex_crank"]
    # Bound the standoffs through both plates, including the M6 heads.
    head_d, head_h = c.bolts["m6"].head
    bridge = []
    for s in crank:
        if s.name.startswith("bridge"):
            post = box(s, -q)
            radius = max(post.hx, head_d / 2)
            reach = post.hy + L.t + head_h
            bridge.append(Envelope(post.x, post.z, -q, 0, radius, reach, radius))
    for post in bridge:
        for member in fixed:
            check("bridge to lift", post, member)
    pivot = c.shoulder_bolts["s8"]
    reach = L.fork_inner + L.t + c.shims["s8"].thickness + pivot.head[1]
    pin = Envelope(
        still + span, still, still, 0, pivot.head[0] / 2, reach, pivot.head[0] / 2
    )
    core = next(s for s in bodies["elbow_hub"] if s.name == "fork_elbow_core")
    for member in fixed:
        check("core to upper arm", box(core, -q, span), member)
    # The strap overlaps the fork in y. Test each cut edge separately so
    # the relief in the ear is respected. Bound a fillet by its circle.
    for segment in hubs.fork_sheet(arm, L).segments():
        if segment[0] == "line":
            _, (x0, z0), (x1, z1) = segment
            x, z = (x0 + x1) / 2, (z0 + z1) / 2
            r = math.hypot(x1 - x0, z1 - z0) / 2
            edge = Envelope(
                span + x * np.cos(q) + z * np.sin(q),
                z * np.cos(q) - x * np.sin(q),
                math.atan2(z1 - z0, x1 - x0) - q,
                L.fork_inner,
                r,
                L.t,
                0,
            )
        else:
            _, (x, z), r, *_ = segment
            edge = Envelope(
                span + x * np.cos(q) + z * np.sin(q),
                z * np.cos(q) - x * np.sin(q),
                still,
                L.fork_inner,
                r,
                L.t,
                r,
            )
        check("fork to strap", edge, upper["tongue_strap+"])
    # Rotate the turret into the upper-arm frame. Include the yoke at any roll.
    base = next(s for s in bodies["turret"] if s.name == "base")
    turret_angle = still - math.radians(lift)
    floor = box(base, turret_angle, offset=-arm.arm.shoulder_height)
    pan = next(
        s
        for s in bodies["turret"]
        if s.axis == "z" and s.shape == "cylinder" and "boss" not in s.name
    )
    pan_box = box(pan, turret_angle, offset=-arm.arm.shoulder_height)
    forearm = []
    for s in bodies["forearm"]:
        if "hardware" in s.name:
            continue
        env = box(s, -q, span, height, True)
        forearm.append(env)
        category = "servo" if s.material == "motor" else "forearm"
        for member in fixed:
            check(category + " to upper arm", env, member)
        for post in bridge:
            check("forearm to bridge", env, post)
        check(f"forearm to turret base at {lift:g}° lift", env, floor)
        check(f"forearm to pan at {lift:g}° lift", env, pan_box)
        if s.material == "motor":
            check(
                "servo to forearm tube", box(s, still), box(bodies["forearm"][0], still)
            )
    # The crank never sweeps below its circumscribed circle, at any lift.
    edge = max(math.hypot(*v) for v in hubs.crank_sheet(arm, L).outline)
    gaps["crank to base"] = (arm.arm.shoulder_height - L.base_z - L.tb - edge) * 1000
    # Both plates have the same envelope. Allow for the larger of the
    # positive side journal and negative side boss extension.
    rods = []
    fork = bodies["elbow_hub"]
    bolts = c.bolts["m3"]
    for x in L.bolt_u:
        radius = bolts.nut[0] / math.sqrt(3)
        member = Envelope(
            still + x, still, still, 0, radius, L.outer + L.t + bolts.nyloc, radius
        )
        for post in bridge:
            check("bridge to clamp", post, member)
        for s in crank:
            if s.name.startswith("pin0_1"):
                check("A pin to clamp", box(s, -q), member)
    for s in crank:
        if s.name.startswith("pin0_1"):
            for member in fixed:
                check("A pin to lift", box(s, -q), member)
    plate = box(next(s for s in crank if s.name == "ring"), -q)

    for h in hinges:
        if h.parent != "elbow_flex_crank" or h.at[1] < 0:
            continue
        px, y, pz = h.at
        x, z = px * np.cos(q) + pz * np.sin(q), pz * np.cos(q) - px * np.sin(q)
        chain = []
        for s in bodies[h.child]:
            b = box(s, still)
            rod = Envelope(x + b.x, z, still, y + b.y, b.hx, b.hy, b.hz)
            chain.append(rod)
            check("rod to elbow pin", rod, pin)
            check(f"rod to turret base at {lift:g}° lift", rod, floor)
            for target in forearm:
                check("rod to forearm", rod, target)
            for post in bridge:
                check("rod to bridge", rod, post)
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
            # A passes underneath B in projection. Include spacers, pin
            # heads and full plate thickness, assuming flush thread tips.
            other = 1 - len(rods)
            for body, origin, prefix in ((crank, 0, ""), (fork, span, "fork_")):
                for part in body:
                    if part.name.startswith(f"{prefix}pin{other}_1"):
                        check("rod to opposite pins", rod, box(part, -q, origin))
        rods.append(chain)
    # These axial and radial bounds hold at every lift and flexion angle.
    # At 0° lift and 160° flexion B points down over the straight leg of
    # the U, so its head sees the full side plate even with a round top.
    side = min(
        abs(s.at[1]) - s.size[1] / 2
        for s in bodies["turret"]
        if s.name.startswith("side")
    )
    pins = [s for s in crank if s.name.startswith("pin1_")]
    pin_y = max(abs(s.at[1]) + s._round[2] / 2 for s in pins)
    pin_radius = max(s.size[0] for s in pins)
    gaps["B pin to turret side"] = 1000 * (side - pin_y)
    # The bend starts one inside radius (one thickness) above the base.
    bend = arm.arm.shoulder_height - L.base_z - 2 * L.tb
    gaps["B pin to turret bend"] = 1000 * (bend - arm.drive.crank - pin_radius)
    motor = c.motors["gim8108"]
    assert motor.housing and motor.housing_holes and motor.boss
    motor_radius = (
        max(motor.housing[0], motor.boss[0], motor.housing_holes.circle + bolts.head[0])
        / 2
    )
    gaps["B pin to motor and screws"] = 1000 * (
        arm.drive.crank - pin_radius - motor_radius
    )
    # Rods and bridge fit inboard of the bend, M3 heads and both bosses.
    inner = min(side - L.tb, side - bolts.head[1], L.lift_face, -L.elbow_face)
    rod_y = max(abs(r.y) + r.hy for chain in rods for r in chain)
    gaps["rod to shoulder mounts"] = 1000 * (inner - rod_y)
    gaps["bridge to shoulder mounts"] = 1000 * (inner - max(p.hy for p in bridge))
    for a in rods[0]:
        for b in rods[1]:
            check("A to B", a, b)
    return gaps
