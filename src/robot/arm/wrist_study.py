"""Screen the distal assembly in the rolling tube's frame. SI except report."""

import json
import math
from dataclasses import replace
from itertools import combinations
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold, OpType

from robot.arm import (
    bowden,
    catalog,
    hand,
    hubs,
    mesh,
    parts,
    routing,
    sheet,
    spec,
    tool,
    tool_drawing,
    tripod,
    wrist_cad,
    wrist_inertia,
)
from robot.arm.bank.detail import strand


def pose(tilt, azimuth):
    """Hinge radians from cone half angle and azimuth in degrees."""
    a, b = np.radians([tilt, azimuth])
    return math.atan2(math.sin(a) * math.cos(b), math.cos(a)), math.asin(
        math.sin(a) * math.sin(b)
    )


def workload(arm, p, d, turns=None):
    """Worst signed margins for any joint torque in the spec's test disk."""
    t = arm.tripod
    length, j = tripod.wrist(arm, p, d)
    inv = np.linalg.inv(np.vstack((-j.T, np.ones(3))))
    tension = inv[:, 2] * 3 * t.pretension
    gain = np.linalg.norm(inv[:, :2], axis=1)
    low, high = tripod.limits(arm)
    turns = turns or routing.angles(arm, p, d)
    factor = np.exp(
        t.friction * (turns["wrist"] + routing.idler_turn(arm) - math.radians(t.flare))
    )
    margin = min(
        np.minimum(tension - low * factor, high[::2] / factor - tension) / gain
    )
    # Bound take-up from the preloaded neutral pose, allowing both legs
    # of the moving idler to shorten as the spring compresses.
    compliance = tripod.compliance()
    stroke = max(
        np.max(
            abs(
                tripod.route(arm, 0, 0).length
                - length
                + compliance * (tension * scale - t.pretension)
            )
            + compliance * scale * gain * t.test_torque
        )
        for scale in (factor, 1 / factor)
    )
    r = bowden.loop(arm, p, d).bends
    closing = routing.closing(arm, turns)
    opening = t.return_force**2 / closing
    finger = t.finger_radius * math.radians(np.ptp(t.finger_range)) + compliance * max(
        closing - opening
    )
    return {
        "torque": margin,
        "travel_mm": 1000 * (arm.bank.pull / 2 - max(stroke, finger)),
        "bend_mm": min(r) * 1000,
        "finger_N": min(
            np.minimum(opening - low, high[1::2][tripod.FINGER_ORDER] - closing)
        ),
    }


def distal(s):
    return s.name.startswith(("pitch_race", "line_guide", "wrist_"))


class Screen:
    """Include the entire yoke, sensor packages and the ends of the tube."""

    def __init__(self, arm, *, attached=True):
        self.arm = arm
        self.bodies, self.hinges = tripod.assembly(arm, attached=attached)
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
        radius = arm.tendon.line / 2
        self.feed = [strand(path, radius) for path in routing.fan(arm)]
        self.links = []
        self.tails = []
        if not attached:
            self.sweep = Manifold()
            return
        self.tails = [
            strand(routing.rounded(path, arm.tripod.cord_bend), radius)
            for path in routing.tails(arm)
        ]
        self.links = [
            strand(path, arm.tripod.link_od / 2) for path in routing.couplers(arm)
        ]
        self.sweep = Manifold.batch_boolean(
            [
                self.finger(k, a)
                for k in self.digits
                for a in np.linspace(*arm.tripod.finger_range, 7)
            ],
            OpType.Add,
        )

    def fixed_gap(self):
        """Same-link cable checks need running only once per design."""
        cap = self.arm.tripod.rim
        minimum = cap
        for i, m in enumerate(self.feed):
            contacts = (
                {
                    f"wrist_cord{i}",
                    f"wrist_exit{i}",
                    "wrist_cartridge",
                    f"wrist_wheel{i}",
                }
                if i < 3
                else {f"wrist_cord{i}", "wrist_cartridge"}
            )
            for name, n in self.fork.items():
                if name in contacts and (m ^ n).volume() > 1e-12:
                    raise spec.SpecError(f"feed {i} intersects {name}")
                if name not in contacts:
                    minimum = min(minimum, m.min_gap(n, cap))
        for i, m in enumerate(self.tails):
            for name, n in self.palm.items():
                if name not in (f"redirect{i}", f"wrist_socket{i}"):
                    minimum = min(minimum, m.min_gap(n, cap))
            for j, k in enumerate(self.digits):
                for s in self.bodies[k]:
                    if i == j and s.name == "drum":
                        continue
                    shape = mesh._solid(s)
                    hinge = self.digits[k]
                    for a in np.linspace(*self.arm.tripod.finger_range, 11):
                        n = shape.rotate((0, 0, hinge.axis[2] * a)).translate(hinge.at)
                        minimum = min(minimum, m.min_gap(n, cap))
        for i, m in enumerate(self.links):
            for n in (
                *self.palm.values(),
                self.sweep,
                *self.tails[:i],
                *self.tails[i + 1 :],
            ):
                minimum = min(minimum, m.min_gap(n, cap))
        for group in (self.feed, self.tails, self.links):
            for m, n in combinations(group, 2):
                minimum = min(minimum, m.min_gap(n, cap))
        return minimum * 1000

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
            for path in routing.wrist_lines(self.arm, p, d)
        ]
        arcs = routing.housings(self.arm, p, d)
        cables.extend(strand(path, self.arm.tripod.housing_od / 2) for path in arcs)
        return cross, palm, tilt(self.sweep), cables, [tilt(m) for m in self.tails]

    def gaps(self, p, d, angles=None):
        cross, palm, fingers, cables, tails = self.geometry(p, d)
        cap = self.arm.tripod.rim

        def gap(m, n):
            return m.min_gap(n, cap) * 1000

        # Exclude only intended joints and the individual cable seats.
        wrist = min(
            gap(m, n) for m in (*palm.values(), fingers) for n in self.fork.values()
        )
        # A smaller search radius avoids testing every triangle inside a
        # close-fitting guide once the wire is known to clear the plate.
        cap = self.arm.tendon.line
        fixed = {**self.fork, **cross, **palm, "fingers": fingers}
        wire = min(
            gap(m, n)
            for i, m in enumerate(cables)
            for key, n in fixed.items()
            if key
            not in (
                (f"wrist_exit{i}", f"terminal{i}", f"knot{i}")
                if i < 3
                else ("wrist_cartridge", f"palm_wrist_socket{i - 3}")
            )
        )
        # The running fits are intentionally tighter than inter-part clearance.
        # Reject interference inside the matched bores separately.
        for i, cable in enumerate(cables[:3]):
            for seat in (self.fork[f"wrist_exit{i}"], palm[f"terminal{i}"]):
                if cable.min_gap(seat, self.arm.tripod.running) == 0:
                    wire = 0
        for housing in cables[3:]:
            if (housing ^ self.fork["wrist_cartridge"]).volume() > 1e-12:
                wire = 0
        for group, others in (
            (self.feed, (*cross.values(), *palm.values(), fingers, *tails)),
            (tails, (*cross.values(), *self.fork.values())),
        ):
            if group:
                wire = min(wire, min(gap(m, n) for m in group for n in others))
        for i, m in enumerate(cables):
            wire = min(wire, min(gap(m, n) for j, n in enumerate(self.feed) if j != i))
            if tails:
                wire = min(
                    wire, min(gap(m, n) for j, n in enumerate(tails) if j + 3 != i)
                )
        for m in self.links:
            moved = m.rotate((0, 0, math.degrees(d))).rotate((0, -math.degrees(p), 0))
            wire = min(
                wire,
                min(
                    gap(moved, n)
                    for n in (*self.fork.values(), *cross.values(), *cables, *self.feed)
                ),
            )
        if not tripod.route(self.arm, p, d).converged:
            wire = 0
        if angles is None:
            angles = routing.angles(self.arm, p, d) if self.digits else {}
        t = self.arm.tripod
        limits = {
            "wrist": math.degrees(math.asin(t.bell_depth / t.bell_radius)),
            "cup": math.degrees(math.asin(t.cup_entry / t.bell_radius)),
            "outlet": t.socket_limit,
        }
        return {
            **{
                key + "_margin_deg": limits[key] - math.degrees(max(values))
                for key, values in angles.items()
                if key != "wrap"
            },
            "rigid_mm": wrist,
            "cable_mm": wire,
            "between_mm": min(gap(m, n) for m, n in combinations(cables, 2)),
        }


def properties(screen, include_wrist):
    """Distal contribution at full extension, about lift and relative fold."""
    links = screen.arm.links
    names = ["hand", *screen.digits]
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


def profiles(screen, folder):
    """Only trial aluminum, separate from the reference order."""
    folder.mkdir(parents=True, exist_ok=True)
    # Retire obsolete generated profiles from earlier runs in the same folder.
    for old in ("blade.dxf", "fork_rib.dxf"):
        (folder / old).unlink(missing_ok=True)
    for key in ("forearm", "hand", *hand.DIGITS):
        for s in screen.bodies[key]:
            if key == "forearm" and s.name not in screen.fork:
                continue
            if s.material == "aluminium" and s.sheet:
                part = s.sheet.sheet
                if part.name == "fan_ear":
                    # Cut undersize for finish reaming. Screen assembled size.
                    seat = hubs.yoke_sheet(screen.arm, hubs.layout(screen.arm)).holes[0]
                    part = replace(part, holes=(seat, *part.holes[1:]))
                (folder / (part.name + ".dxf")).write_text(sheet.dxf(part))


def print_samples(screen, folder):
    """One of each new print, in millimetres. Reuse around the tube axis."""
    folder.mkdir(parents=True, exist_ok=True)
    for name, part in (
        ("cartridge", screen.fork["wrist_cartridge"]),
        ("sheave", screen.fork["wrist_wheel0"]),
        ("fairlead", screen.fork["wrist_exit0"]),
        ("cup", screen.palm["terminal0"]),
    ):
        # The first wheel runs on Y, the other sections are axial.
        geom = part.rotate((90, 0, 0) if name == "sheave" else (0, -90, 0))
        surf = geom.to_mesh()
        obj = trimesh.Trimesh(surf.vert_properties[:, :3] * 1000, surf.tri_verts)
        if not obj.is_volume or obj.body_count != 1:
            raise spec.SpecError(f"invalid {name} sample")
        obj.apply_translation([-obj.centroid[0], -obj.centroid[1], -obj.bounds[0, 2]])
        obj.export(folder / (name + ".stl"))


def view(screen, path, tilt, azimuth):
    """Articulated inspection snapshot, metres. Keep every piece selectable."""
    p, d = pose(tilt, azimuth)
    cross, palm, _, cables, tails = screen.geometry(p, d)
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
            if key in group:
                shape = group[key]
                if link == "forearm" and (
                    key == "tube" or key.startswith("wrist_cord")
                ):
                    shape = mesh._solid(wrist_cad.inspection(arm, s)).translate(
                        (-arm.links["forearm"].length, 0, 0)
                    )
                add(link + "." + s.name, shape, arm.materials[s.material].color)
    for k, j in screen.digits.items():
        for s in screen.bodies[k]:
            obj = (
                mesh._solid(s)
                .translate(j.at)
                .rotate((0, 0, math.degrees(d)))
                .rotate((0, -math.degrees(p), 0))
            )
            add(k + "." + s.name, obj, arm.materials[s.material].color)
    if screen.digits:
        for i, line in enumerate(routing.couplers(arm, np.zeros(3))):
            add(
                f"coupler{i}",
                strand(line @ bowden.rotation(p, d).T, arm.tripod.link_od / 2),
                "#ef5930",
            )
    names = (
        *tripod.CHANNELS[::2],
        *(hand.DIGITS if screen.digits else [f"port{k}" for k in tool.PORTS]),
    )
    for prefix, labels, paths in (
        ("feed.", names, screen.feed),
        ("tail.", screen.digits, tails),
    ):
        for label, m in zip(labels, paths, strict=True):
            add(prefix + label, m, "#f5be44")
    for k, m in enumerate(cables):
        add(
            names[k],
            m,
            "#f5be44" if k < 3 else "#be6af0",
        )
    scene.export(path)


def check_change(screen, bare):
    """Check neutral, closed-hand withdrawal with power and lines unplugged."""
    t = screen.arm.tripod
    loose = {
        k: m
        for k, m in screen.palm.items()
        if k not in bare.palm and not (k.startswith("mount") and k.endswith("_nut"))
    }
    loose.update({k: screen.finger(k, 0) for k in screen.digits})
    fixed = {**bare.fork, **bare.cross, **bare.palm}
    _, _, _, cables, _ = bare.geometry(0, 0)
    fixed.update({f"path{i}": m for i, m in enumerate(cables)})
    for offset in np.linspace(0, t.radius, 25):
        for name, m in loose.items():
            moved = m.translate((offset, 0, 0))
            for key, n in fixed.items():
                if (moved ^ n).volume() > 1e-12:
                    raise spec.SpecError(f"{name} blocked by {key} during removal")
    # The nuts back off first. The screws and slip spacers leave with the shoe.
    # Allow a flat spanner to approach from ±Z with its jaws on the Y flats.
    bolt = catalog.load().bolts["m3"]
    reach = tool.mount_length(t) - t.adapter - t.stand - t.plate
    width = 2 * bolt.nut[0]
    depth = reach + bolt.nut[1] + t.clearance
    for hole in tool.pattern(t)[:-1]:
        y, z = hole.at
        offset = -width / 2 if z > 0 else width / 2 - t.radius
        wrench = Manifold.cube((depth, width, t.radius)).translate(
            (t.anchor - depth, y - width / 2, z + offset)
        )
        for key, n in fixed.items():
            if (wrench ^ n).volume() > 1e-12:
                raise spec.SpecError(f"spanner blocked by {key}")
    # Straight driver access from the front, with the digits closed.
    for hole in tool.pattern(t)[:-1]:
        y, z = hole.at
        length = screen.arm.reach
        driver = (
            Manifold.cylinder(length, bolt.diameter / 2)
            .rotate((0, 90, 0))
            .translate((tool.face(t) + t.adapter, y, z))
        )
        for key, n in loose.items():
            if not key.startswith("mount") and (driver ^ n).volume() > 1e-12:
                raise spec.SpecError(f"driver blocked by {key}")


def run(folder):
    screen = Screen(spec.load())
    t = screen.arm.tripod
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "neutral.json").write_text(
        json.dumps(wrist_cad.script(screen), indent=2) + "\n"
    )
    view(screen, folder / "neutral.glb", 0, 0)
    view(screen, folder / "tilted.glb", t.tilt, 45)
    bare = Screen(screen.arm, attached=False)
    view(bare, folder / "receiver.glb", 0, 0)
    (folder / "receiver.json").write_text(
        json.dumps(wrist_cad.script(bare), indent=2) + "\n"
    )
    (folder / "interface.svg").write_text(tool_drawing.drawing(screen.arm))
    profiles(screen, folder / "profiles")
    print_samples(screen, folder / "prints")
    wrist_cad.template(screen.arm, folder)
    check_change(screen, bare)
    print(f"TPU tip compliance {hand.flexibility(screen.arm) * 1000:.2f} mm/N")
    print(f"Receiver package {properties(bare, True)[0]:.2f} g")
    fixed = screen.fixed_gap()
    print(f"Fixed cable clearance {fixed:.3f} mm")
    verify(t, {"cable_mm": fixed})
    for name, angles in wrist_inertia.POSES.items():
        receiver = wrist_inertia.measure(bare, angles)
        print(
            name,
            "receiver kg m²",
            " ".join(
                f"{axis}={v:.9f}"
                for axis, v in zip(wrist_inertia.AXES, receiver, strict=True)
            ),
        )
        values = wrist_inertia.measure(screen, angles)
        print(
            name,
            "kg m²",
            " ".join(
                f"{axis}={v:.9f} ({v / ref - 1:+.1%})"
                for axis, v, ref in zip(
                    wrist_inertia.AXES,
                    values,
                    wrist_inertia.REFERENCE[name],
                    strict=True,
                )
            ),
        )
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
            if angle > t.tilt and not tripod.route(screen.arm, p, d).converged:
                print(
                    f"{angle:g}° no feasible tangent at azimuth {az}°. Ending overtravel study."
                )
                return
            turns = routing.angles(screen.arm, p, d)
            rows.append(workload(screen.arm, p, d, turns) | screen.gaps(p, d, turns))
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
