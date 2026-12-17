"""Screen the distal assembly in the rolling tube's frame. SI except report."""

import json
import math
from itertools import combinations
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold, OpType

from robot.arm import bowden, hand, mesh, parts, spec, tripod, wrist_cad
from robot.arm.bank.detail import strand


def pose(tilt, azimuth):
    """Hinge radians from cone half angle and azimuth in degrees."""
    a, b = np.radians([tilt, azimuth])
    return math.atan2(math.sin(a) * math.cos(b), math.cos(a)), math.asin(
        math.sin(a) * math.sin(b)
    )


def workload(arm, p, d):
    """Worst signed margins for any joint torque in the spec's test disk."""
    t = arm.tripod
    length, j = tripod.wrist(arm, p, d)
    inv = np.linalg.inv(np.vstack((-j.T, np.ones(3))))
    tension = inv[:, 2] * 3 * t.pretension
    gain = np.linalg.norm(inv[:, :2], axis=1)
    low, high = tripod.limits(arm)
    margin = min(np.minimum(tension - low, high[::2] - tension) / gain)
    # Bound take-up from the preloaded neutral pose, allowing both legs
    # of the moving idler to shorten as the spring compresses.
    compliance = tripod.compliance()
    stroke = max(
        abs(t.guide + t.anchor - length + compliance * (tension - t.pretension))
        + compliance * gain * t.test_torque
    )
    _, r = bowden.routes(t, p, d)
    closing = bowden.closing_force(t, r)
    opening = t.return_force**2 / closing
    finger = t.finger_radius * math.radians(np.ptp(t.finger_range)) + compliance * max(
        closing - opening
    )
    return {
        "torque": margin,
        "travel_mm": 1000 * (arm.bank.pull / 2 - max(stroke, finger)),
        "bend_mm": min(r) * 1000,
        "finger_N": min(np.minimum(opening - low, high[1::2] - closing)),
    }


def distal(s):
    return s.name.startswith(("pitch_race", "line_guide", "wrist_"))


class Screen:
    """Include the entire yoke, sensor packages and the ends of the tube."""

    def __init__(self, arm):
        self.arm = arm
        self.bodies, self.hinges = tripod.assembly(arm)
        x = arm.links["forearm"].length
        self.fork = {
            s.name: mesh._solid(s).translate((-x, 0, 0))
            for s in self.bodies["forearm"]
            if distal(s) or s.name.startswith("yoke_") or s.name == "tube"
        }
        self.cross = {s.name: mesh._solid(s) for s in self.bodies["carrier"]}
        self.palm = {s.name: mesh._solid(s) for s in self.bodies["hand"]}
        self.digits = {j.name: j for j in self.hinges if j.name in hand.DIGITS}
        self.fingers = {
            k: Manifold.batch_boolean(
                [mesh._solid(s) for s in self.bodies[k]], OpType.Add
            )
            for k in self.digits
        }
        self.sweep = Manifold.batch_boolean(
            [
                self.finger(k, a)
                for k in self.digits
                for a in np.linspace(*arm.tripod.finger_range, 7)
            ],
            OpType.Add,
        )

    def finger(self, name, angle):
        j = self.digits[name]
        return self.fingers[name].rotate((0, 0, j.axis[2] * angle)).translate(j.at)

    def geometry(self, p, d):
        a, b = map(math.degrees, (p, d))

        def tilt(m):
            return m.rotate((0, 0, b)).rotate((0, -a, 0))

        cross = {k: m.rotate((0, -a, 0)) for k, m in self.cross.items()}
        palm = {
            ("palm_" + k if k.startswith("wrist_socket") else k): tilt(m)
            for k, m in self.palm.items()
        }
        cables = [
            strand(path, self.arm.tendon.line / 2)
            for path in tripod.spans(self.arm, p, d)
        ]
        arcs, _ = bowden.routes(self.arm.tripod, p, d)
        cables.extend(strand(path, self.arm.tripod.housing_od / 2) for path in arcs)
        return cross, palm, tilt(self.sweep), cables

    def gaps(self, p, d):
        cross, palm, fingers, cables = self.geometry(p, d)
        cap = self.arm.tripod.rim

        def gap(m, n):
            return m.min_gap(n, cap) * 1000

        # Exclude only intended joints and the individual cable seats.
        wrist = min(
            gap(m, n) for m in (*palm.values(), fingers) for n in self.fork.values()
        )
        fixed = {**self.fork, **cross, **palm, "fingers": fingers}
        wire = min(
            gap(m, n)
            for i, m in enumerate(cables)
            for key, n in fixed.items()
            if key
            not in (
                ("line_guide", "anchor")
                if i < 3
                else (f"wrist_socket{i - 3}", f"palm_wrist_socket{i - 3}")
            )
        )
        return {
            "rigid_mm": wrist,
            "cable_mm": wire,
            "between_mm": min(gap(m, n) for m, n in combinations(cables, 2)),
        }


def properties(screen, include_wrist):
    """Distal contribution at full extension, about lift and relative fold."""
    links = screen.arm.links
    names = ["hand", *hand.DIGITS]
    if include_wrist:
        names.extend(["carrier", "forearm"])
    total = np.zeros(3)
    for name in names:
        solids = screen.bodies[name]
        at = np.zeros(3)
        if name == "forearm":
            solids = [s for s in solids if distal(s)]
            at[0] = -links["forearm"].length
        if name in screen.digits:
            at = np.array(screen.digits[name].at)
        mass, com, tensor = parts.mass_properties(solids)
        x, _, z = at + com + np.array(links["forearm"].end) + links["elbow_hub"].end
        total[0] += mass * 1000
        for i, dx in enumerate((links["upper_arm"].length, 0), 1):
            total[i] += tensor[1][1] + mass * ((x + dx) ** 2 + z**2)
    return total


def comparison(screen):
    """Optimistic fixed-axle budgets: same fingers, reader boards and seats.

    Reserve ring magnets on independent hubs and polymer finger sleeves.
    Give the alternative free space for the radial readheads and keep the
    common thumb's face on the centre plane, even though it needs reshaping.
    """
    arm = screen.arm
    c, t = arm.claw, arm.tripod
    mass = properties(screen, False)[0] / 1000
    angle = math.radians(t.finger_range[1])
    tip = arm.claw_tip[0]
    aperture = 2 * (tip * math.sin(angle) + c.offset * (1 - math.cos(angle)))
    yield "split", mass * 1000, aperture * 1000

    def tube(outer, inner, length, material):
        return (
            math.pi * (outer**2 - inner**2) * length * arm.materials[material].density
        )

    od, inside, depth = t.ring
    ring = tube(od / 2, inside / 2, depth, "magnet")
    sleeve = tube(c.pin, c.pin - t.liner, c.width, "petg")
    fixed_radius = c.pin - t.liner - t.running
    axle = tube(fixed_radius, t.shaft_bore / 2, 3 * hand.spacing(arm) + t.web, "carbon")
    for all_three in (False, True):
        changed = hand.DIGITS if all_three else hand.DIGITS[1:]
        moving = sum(
            s.mass for k in changed for s in screen.bodies[k] if s.name != "finger"
        )
        # Four fixed seats along the common axis. Replace the former liners
        # with bonded carbon webs drilled for the smaller stationary axle.
        web_delta = sum(
            s.mass for s in hand.cheeks(arm, all_three) if s.name.startswith("web")
        ) - sum(s.mass for s in hand.cheeks(arm) if s.name.startswith("web"))
        bushes = [s for s in hand.cheeks(arm) if s.name.startswith("bush")]
        removed = sum(s.mass for s in bushes if all_three or s.at[1] < 0)
        fill = 4 * tube(c.pin + t.running + t.liner, fixed_radius, t.web, "carbon")
        estimate = (
            mass
            - moving
            + axle
            + len(changed) * (ring + sleeve)
            + web_delta
            - removed
            + fill
        )
        yield (
            ("common" if all_three else "paired"),
            estimate * 1000,
            1000 * (2 * tip * math.sin(angle) if all_three else aperture),
        )


def view(screen, path, tilt, azimuth):
    """Articulated inspection snapshot, metres. Keep every piece selectable."""
    p, d = pose(tilt, azimuth)
    cross, palm, _, cables = screen.geometry(p, d)
    scene = trimesh.Scene()
    arm = screen.arm

    def add(name, shape, color):
        m = shape.to_mesh()
        obj = trimesh.Trimesh(m.vert_properties[:, :3], m.tri_verts, process=False)
        obj.visual.face_colors = trimesh.visual.color.hex_to_rgba(color)
        scene.add_geometry(obj, node_name=name, geom_name=name)

    for link, group in (("forearm", screen.fork), ("carrier", cross), ("hand", palm)):
        for s in screen.bodies[link]:
            key = (
                "palm_" if link == "hand" and s.name.startswith("wrist_socket") else ""
            ) + s.name
            if key in group and key != "tube":
                add(link + "." + s.name, group[key], arm.materials[s.material].color)
    for k, j in screen.digits.items():
        for s in screen.bodies[k]:
            obj = (
                mesh._solid(s)
                .translate(j.at)
                .rotate((0, 0, math.degrees(d)))
                .rotate((0, -math.degrees(p), 0))
            )
            add(k + "." + s.name, obj, arm.materials[s.material].color)
    for k, m in enumerate(cables):
        add(
            tripod.CHANNELS[2 * (k % 3) + int(k >= 3)],
            m,
            "#f5be44" if k < 3 else "#be6af0",
        )
    scene.export(path)


def run(folder):
    screen = Screen(spec.load())
    t = screen.arm.tripod
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "neutral.json").write_text(
        json.dumps(wrist_cad.script(screen), indent=2) + "\n"
    )
    view(screen, folder / "neutral.glb", 0, 0)
    view(screen, folder / "tilted.glb", t.tilt, 45)
    for design, mass, opening in comparison(screen):
        print(f"{design}: {mass:.2f} g, {opening:.2f} mm tip opening")
    for include in (False, True):
        mass, lift, fold = properties(screen, include)
        print(
            f"Include wrist {include}: {mass:.2f} g, lift {lift:.6f}, fold {fold:.6f} kg m²"
        )
    for angle in sorted({*range(0, 61, 5), t.tilt, t.tilt + 1}):
        rows = []
        step = 1 if angle == t.tilt else 5
        for az in range(0, 360, step) if angle else [0]:
            p, d = pose(angle, az)
            rows.append(workload(screen.arm, p, d) | screen.gaps(p, d))
        minima = {k: min(row[k] for row in rows) for k in rows[0]}
        print(
            f"{angle:g}°",
            " ".join(f"{k}={v:.3f}" for k, v in minima.items()),
            flush=True,
        )
        if angle <= t.tilt:
            verify(t, minima)


def verify(t, row):
    for k, v in row.items():
        required = {
            "torque": t.test_torque,
            "bend_mm": 1000 * t.bend,
            "cable_mm": 1000 * t.clearance,
            "rigid_mm": 1000 * t.clearance,
            "between_mm": 1000 * t.clearance,
        }.get(k, 0.0)
        if v < required:
            raise spec.SpecError(f"{k} below wrist study minimum {required}")


if __name__ == "__main__":
    run(Path("build/wrist"))
