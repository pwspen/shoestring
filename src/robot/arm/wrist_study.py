"""Screen the distal assembly in the rolling tube's frame. SI except report."""

import json
import math
from itertools import combinations
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold, OpType

from robot.arm import (
    bowden,
    catalog,
    fairlead,
    hand,
    idler_support,
    mesh,
    parts,
    routing,
    sheet,
    spec,
    swivel,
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
    path = tripod.route(arm, p, d)
    if t.wide:
        from robot.arm import wide_wrist

        _, _, tension = wide_wrist.capacity(arm, path)
        factor = wide_wrist.friction(arm, path)
    else:
        factor = np.exp(
            t.friction
            * (turns["wrist"] + routing.idler_turn(arm) - math.radians(t.flare))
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
    # Evaluate reaction on the fixed stub for a full turn of load directions.
    # These are cable loads only. Exclude contact, gravity and housing reactions.
    angles = np.radians(np.arange(0, 360, 5))
    loads = (
        tension
        + t.test_torque
        * np.stack((np.cos(angles), np.sin(angles)), axis=1)
        @ inv[:, :2].T
    )
    force = loads @ path.v
    moment = loads @ np.cross(path.end, path.v)
    return {
        "peak_side_N": np.linalg.norm(force[:, 1:], axis=1).max(),
        "peak_roll_Nm": abs(moment[:, 0]).max(),
        "torque": margin,
        "min_tension_N": min(tension - gain * t.test_torque),
        "travel_mm": 1000 * (arm.bank.pull / 2 - max(stroke, finger)),
        "bend_mm": min(r) * 1000,
        "max_wrap_deg": math.degrees(max(turns["wrap"])),
        "finger_N": min(
            np.minimum(opening - low, high[1::2][tripod.FINGER_ORDER] - closing)
        ),
    }


def distal(s):
    return s.name.startswith("wrist_")


class Screen:
    """Include the entire cap, sensor packages and the ends of the tube."""

    def __init__(self, arm, *, attached=True):
        self.arm = arm
        self.bodies, self.hinges = tripod.assembly(
            arm, attached=attached, reference=True
        )
        x = arm.links["forearm"].length
        self.fork = {
            s.name: mesh._solid(s).translate((-x, 0, 0))
            for s in self.bodies["forearm"]
            if distal(s) or s.name == "tube"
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
        self.tails = [strand(path, radius) for path in routing.tails(arm)]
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
            contacts.add("wrist_seat")
            for name, n in self.fork.items():
                if name in contacts and (m ^ n).volume() > 1e-12:
                    raise spec.SpecError(f"feed {i} intersects {name}")
                if name not in contacts:
                    minimum = min(minimum, m.min_gap(n, cap))
        for i, m in enumerate(self.tails):
            for name, n in self.palm.items():
                if name != f"wrist_socket{i}":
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
        # The bead centres stay seated. Only the small bead and knot rock
        # relative to the plate, so inspect them along the actual free tangent.
        path = tripod.route(self.arm, p, d)
        for i, point in enumerate(tripod.eyes(self.arm)):
            for part in fairlead.anchor(
                self.arm, i, point, path.v[i] @ bowden.rotation(p, d)
            ):
                palm[part.name] = tilt(mesh._solid(part))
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
            gap(m, n)
            for a, m in [*palm.items(), ("fingers", fingers)]
            for b, n in self.fork.items()
            if not (self.arm.tripod.wide and a == b == "wrist_yoke")
        )
        # A smaller search radius avoids testing every triangle inside a
        # close-fitting guide once the wire is known to clear the plate.
        cap = self.arm.tendon.line
        # Both hubs, screws and reader envelopes have matching names.
        fixed = {
            **self.fork,
            **cross,
            **{"moving_" + k: v for k, v in palm.items()},
            "fingers": fingers,
        }
        wire = min(
            gap(m, n)
            for i, m in enumerate(cables)
            for key, n in fixed.items()
            if key
            not in (
                (
                    f"wrist_exit{i}",
                    f"wrist_flare{i}",
                    f"wrist_bar{i}",
                    f"moving_terminal{i}",
                    f"moving_knot{i}",
                )
                if i < 3
                else (
                    "wrist_seat",
                    "wrist_cartridge",
                    "wrist_hub",
                    f"moving_palm_wrist_socket{i - 3}",
                )
            )
        )
        # The running fits are intentionally tighter than inter-part clearance.
        # Reject interference inside the matched bores separately.
        for i, cable in enumerate(cables[:3]):
            outlet = "wrist_flare" if self.arm.tripod.wide else "wrist_exit"
            for seat in (self.fork[f"{outlet}{i}"], palm[f"terminal{i}"]):
                if cable.min_gap(seat, self.arm.tripod.running) == 0:
                    wire = 0
        for i, housing in enumerate(cables[3:]):
            for seat in (
                self.fork["wrist_seat"],
                self.fork["wrist_cartridge"],
                palm[f"palm_wrist_socket{i}"],
            ):
                if (housing ^ seat).volume() > 1e-12:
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
        # The ball and stopper follow the tangent instead of being locked to
        # the tool. Check their travel against other moving hardware too.
        for i in range(3):
            for name in (f"terminal{i}", f"knot{i}"):
                for key, n in palm.items():
                    if key not in (f"terminal{i}", f"knot{i}", "anchor"):
                        wrist = min(wrist, gap(palm[name], n))
                wrist = min(wrist, gap(palm[name], fingers))
            wrist = min(wrist, gap(palm[f"knot{i}"], palm["anchor"]))
        if not tripod.route(self.arm, p, d).converged:
            wire = 0
        if angles is None:
            angles = routing.angles(self.arm, p, d)
        t = self.arm.tripod
        if t.wide:
            return {
                "rigid_mm": wrist,
                "cable_mm": wire,
                "between_mm": min(gap(m, n) for m, n in combinations(cables, 2)),
                "yokes_mm": gap(self.fork["wrist_yoke"], palm["wrist_yoke"]),
            }
        limits = {
            "wrist": math.degrees(math.asin(t.bell_depth / t.bell_radius)),
            # Support cone at the interrupted rim, projected across the slot.
            "ball": math.degrees(
                math.atan2(
                    math.sqrt(t.key_seat**2 - t.line_bore**2) / 2, fairlead.rise(t)
                )
            ),
        }
        return {
            **{
                key + "_margin_deg": limits[key] - math.degrees(max(values))
                for key, values in angles.items()
                if key != "wrap"
            },
            "inlet_margin_deg": math.degrees(
                math.asin(t.bell_inlet / t.bell_radius) - routing.idler_turn(self.arm)
            )
            + t.flare,
            "rigid_mm": wrist,
            "cable_mm": wire,
            "ferrule_hub_mm": min(gap(m, self.fork["wrist_hub"]) for m in cables[3:]),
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
    for old in (
        "blade.dxf",
        "fork_rib.dxf",
        "guide.dxf",
        "wrist_rib.dxf",
        "fan_ear.dxf",
    ):
        (folder / old).unlink(missing_ok=True)
    if screen.arm.tripod.wide:
        (folder / "idler_cheek.dxf").unlink(missing_ok=True)
    else:
        cheek = idler_support.flat(screen.arm)
        (folder / (cheek.name + ".dxf")).write_text(sheet.dxf(cheek))
    for key in ("forearm", "hand", *hand.DIGITS):
        for s in screen.bodies[key]:
            if key == "forearm" and s.name not in screen.fork:
                continue
            if s.material == "aluminium" and s.sheet:
                part = s.sheet.sheet
                (folder / (part.name + ".dxf")).write_text(sheet.dxf(part))


def print_samples(screen, folder):
    """One of each new print, in millimetres. Reuse around the tube axis."""
    folder.mkdir(parents=True, exist_ok=True)
    for old in (
        "fairlead.stl",
        "sheave.stl",
        "guide.stl",
        "cup.stl",
        "cheek.stl",
        "cartridge.stl",
        "bridge.stl",
        "cheek_positive.stl",
        "cheek_negative.stl",
    ):
        (folder / old).unlink(missing_ok=True)
    for name, part in (
        ("collar", screen.fork["wrist_collar"]),
        *((f"stop{i}", screen.palm[f"wrist_socket{i}"]) for i in range(3)),
    ):
        geom = part.rotate((0, -90, 0))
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
            add(prefix + label, m, arm.materials["tendon"].color)
    for k, m in enumerate(cables):
        add(
            names[k],
            m,
            arm.materials["tendon"].color if k < 3 else "#be6af0",
        )
    scene.export(path)


def check_mount(bare):
    """Straight driver access in assembly order, before threading cables."""
    t = bare.arm.tripod
    for moving, group in enumerate((bare.fork, bare.palm)):
        for name, m in group.items():
            radial = name.startswith(("wrist_hub_set", "wrist_joint_set"))
            pinch = name == "wrist_pinch_head"
            station = name.startswith("wrist_station")
            flange = name.startswith("wrist_hub")
            if not radial and not (
                name.endswith("_head") and (pinch or station or flange)
            ):
                continue
            bounds = np.reshape(m.bounding_box(), (2, 3))
            axis = 1 + moving if radial else int(pinch)
            negative = flange and not moving and not radial
            direction = np.eye(3)[axis] * (-1 if negative else 1)
            start = bounds.mean(axis=0)
            start[axis] = bounds[0 if negative else 1, axis]
            # Allow a shank up to screw diameter on socket heads, or 2/3
            # of the set screw diameter inside its recessed radial bore.
            size = np.ptp(bounds, axis=0)[(axis + 1) % 3]
            radius = size / 3 if radial else catalog.load().bolts["m3"].diameter / 2
            driver = strand(np.array([start, start + 2 * t.radius * direction]), radius)
            for other, n in group.items():
                if other == name or other.startswith(
                    ("wrist_cord", "terminal", "knot", "port")
                ):
                    continue
                # Fit the rear flange bolts before sliding on the tube.
                # Secure both hub set screws on the subassembly before adding guides.
                if name.startswith("wrist_hub_set") and other.startswith(
                    (
                        "wrist_exit",
                        "wrist_cheek",
                        "wrist_station",
                        "wrist_wheel",
                        "wrist_axle",
                    )
                ):
                    continue
                # On the wide wrist, clamp the shafts before installing the
                # brackets. Fit the transverse straps and sleeves last.
                if t.wide and not moving:
                    if radial and other.startswith("wrist_bracket"):
                        continue
                    if (radial or station) and other.startswith(
                        ("wrist_bridge", "wrist_bar", "wrist_flare")
                    ):
                        continue
                if negative and other in ("tube", "wrist_collar"):
                    continue
                if (driver ^ n).volume() > 1e-12:
                    raise spec.SpecError(f"{name} driver blocked by {other}")


def check_change(screen, bare):
    """Check neutral, closed-hand withdrawal with power and lines unplugged."""
    t = screen.arm.tripod
    loose = {
        k: m
        for k, m in screen.palm.items()
        if k not in bare.palm and not (k.startswith("mount") and k.endswith("_nut"))
    }
    loose.update({k: screen.finger(k, 0) for k in screen.digits})
    fixed = {
        **{"fixed_" + k: v for k, v in bare.fork.items()},
        **bare.cross,
        **bare.palm,
    }
    _, _, _, cables, _ = bare.geometry(0, 0)
    fixed.update({f"path{i}": m for i, m in enumerate(cables)})
    # With the fingers restrained closed, withdraw the two upper collars
    # upwards and the third downwards. Include radial handling clearance.
    for i, line in enumerate(routing.couplers(screen.arm, np.zeros(3))):
        envelope = strand(line, t.link_od / 2 + t.clearance)
        dz = t.radius if i < 2 else -t.radius
        access = Manifold.batch_hull([envelope, envelope.translate((0, 0, dz))])
        for key, n in (loose | fixed).items():
            if key.startswith("port") and key.endswith(("_stop", "_cord")):
                continue
            if (n ^ access).volume() > 1e-12:
                raise spec.SpecError(f"release {i} blocked by {key}")
    for offset in np.linspace(0, t.radius, 25):
        for name, m in loose.items():
            moved = m.translate((offset, 0, 0))
            for key, n in fixed.items():
                if (moved ^ n).volume() > 1e-12:
                    raise spec.SpecError(f"{name} blocked by {key} during removal")
    # The nuts back off first. The screws and slip spacers leave with the shoe.
    # Approach from above or below. Clock the lower right nut for an angled wrench.
    bolt = catalog.load().bolts["m3"]
    reach = tool.mount_length(t) - t.adapter - t.stand - t.plate
    width = t.wide.spanner if t.wide else 2 * bolt.nut[0]
    depth = reach + bolt.nut[1] + t.clearance
    for hole in tool.pattern(t)[:-1]:
        y, z = hole.at
        offset = -width / 2 if z > 0 else width / 2 - t.radius
        wrench = Manifold.cube((depth, width, t.radius)).translate(
            (t.anchor - depth, y - width / 2, z + offset)
        )
        if y > 0 and z < 0:
            # Swing the handle outboard past the third sheath.
            wrench = (
                wrench.translate((0, -y, -z)).rotate((45, 0, 0)).translate((0, y, z))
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


def export(screen, folder):
    t = screen.arm.tripod
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "neutral.json").write_text(
        json.dumps(wrist_cad.script(screen), indent=2) + "\n"
    )
    view(screen, folder / "neutral.glb", 0, 0)
    view(screen, folder / "tilted.glb", t.tilt, 0 if t.wide else 45)
    bare = Screen(screen.arm, attached=False)
    view(bare, folder / "receiver.glb", 0, 0)
    (folder / "receiver.json").write_text(
        json.dumps(wrist_cad.script(bare), indent=2) + "\n"
    )
    (folder / "interface.svg").write_text(tool_drawing.drawing(screen.arm))
    profiles(screen, folder / "profiles")
    print_samples(screen, folder / "prints")
    wrist_cad.template(screen.arm, folder)
    return bare


def reference(folder):
    """Reproduce the 45° cone and swivel comparison."""
    screen = Screen(spec.load(wide=False))
    t = screen.arm.tripod
    bare = export(screen, folder)
    poses = [
        pose(angle, az) for angle in range(int(t.tilt) + 1) for az in range(0, 360, 2)
    ]
    trials = swivel.sweep(
        screen.arm, poses, np.arange(42, 57, 2) * 0.001, np.arange(0, 7, 2) * 0.001
    )
    with (folder / "swivels.csv").open("w") as report:
        print(
            "rear_mm,radius_mm,advance_mm,flip,min_wrap_deg,ideal_disk_Nm", file=report
        )
        for rear, radius, advance, flip, wrap, disk in trials:
            print(
                f"{rear * 1000:g},{radius * 1000:g},{advance * 1000:g},{flip},{wrap:.4f},{disk:.5f}",
                file=report,
            )
    check_mount(bare)
    check_change(screen, bare)
    print(f"TPU tip compliance {hand.flexibility(screen.arm) * 1000:.2f} mm/N")
    for label, model in (("receiver", bare), ("loaded", screen)):
        package = properties(model, True)[0]
        tube = next(s for s in model.bodies["forearm"] if s.name == "tube")
        print(
            f"{label} {package:.2f} g, with {tube.size[2] * 1000:g} mm tube {package + 1000 * tube.mass:.2f} g"
        )
    print(
        f"Tube lip to tip {(t.guide + t.fan + t.rotor_station + screen.arm.claw_tip[0]) * 1000:.1f} mm"
    )
    fixed = screen.fixed_gap()
    print(f"Fixed cable clearance {fixed:.3f} mm")
    verify(t, {"cable_mm": fixed})
    upstream = wrist_inertia.upstream(screen)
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
        print(
            name,
            "whole arm kg m²",
            " ".join(
                f"{axis}={v:.9f} ({v / ref - 1:+.1%})"
                for axis, v, ref in zip(
                    wrist_inertia.AXES,
                    values + upstream,
                    wrist_inertia.REFERENCE[name] + upstream,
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
        for key in ("max_wrap_deg", "peak_side_N", "peak_roll_Nm"):
            minima[key] = max(row[key] for row in rows)
        print(
            f"{angle:g}°",
            " ".join(f"{k}={v:.3f}" for k, v in minima.items()),
            flush=True,
        )
        if angle <= t.tilt:
            verify(t, minima)
        elif minima["rigid_mm"] <= 0 or minima["cable_mm"] <= 0:
            print("Interference. Ending overtravel study.")
            break


def verify(t, row):
    for k, v in row.items():
        required = {
            "torque": t.test_torque,
            "bend_mm": 1000 * t.bend,
            "cable_mm": 1000 * t.clearance,
            # Fixed socket fit beside flange, independently of the moving spans.
            "ferrule_hub_mm": 2000 * t.running,
            "rigid_mm": 1000 * t.clearance,
            "between_mm": 1000 * t.clearance,
        }.get(k, 0.0)
        if v < required:
            raise spec.SpecError(f"{k} below wrist study minimum {required}")


def run(folder):
    from robot.arm import wide_study

    wide_study.run(folder)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference", action="store_true", help="screen the 45° wrist")
    if parser.parse_args().reference:
        reference(Path("build/wrist-reference"))
    else:
        run(Path("build/wrist"))
