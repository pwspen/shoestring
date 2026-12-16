"""Print tooling in mm. Axles point along Z. The weight hangs toward +X."""

import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import manifold3d as mf
import trimesh

from robot.arm import catalog, jig_mesh
from robot.arm.spec import SpecError
from robot.arm.tendon import Sensor, sensor

MM = 1000
# Bench tooling stock in mm. Ends of each stack measured from the rear of the base.
BASE = 10
CAM = 9
WEB = 3.5
SHOE = 5
SHOE_WIDTH = 22
FRAME = 16.6
LID = 1.2
PILLAR = 10
RIM_GAP = 0.5
BRIDGE = 12
CAGE_BOLT_X = 16.5
ENCODER_PITCH = 46
MAGNET = (6, 2)
COVER_SLOT = 15


@dataclass(frozen=True)
class Rig:
    model: Sensor
    stock: catalog.Catalog

    @property
    def radius(self):
        return self.stock.bearings["625"].outer * MM / 2

    @property
    def seat(self):
        return 2 * self.radius + self.model.design.seat_fit * MM

    @property
    def half(self):
        return self.model.design.stroke * MM / 2

    @property
    def pocket(self):
        # Compression at low stop set by a removable 2 mm preload pad.
        return self.half - self.radius - SHOE - self.model.relaxed * MM - 2

    @property
    def cage_holes(self):
        return [
            (x, y)
            for x in (-CAGE_BOLT_X, CAGE_BOLT_X)
            for y in (
                self.radius + self.half + 5,
                -self.radius - self.half - SHOE - 9,
                self.pocket - 2,
            )
        ]

    @property
    def span(self):
        return self.model.design.span * MM

    @property
    def offset(self):
        return self.model.design.offset * MM

    @property
    def bridge_holes(self):
        return [(-self.offset + side * ENCODER_PITCH / 2, 0) for side in (-1, 1)]

    @property
    def grip(self):
        """Shoulder length, inner stack up to web, printed web before M4 nut."""
        b = self.stock.bearings["625"].width * MM
        shim = self.stock.shims["s5"].thickness * MM
        pivot = 2 * b + shim * 2
        moving = 2 * b + 8 + 7.5
        top = BASE + shim + CAM + moving
        return {
            "pivot": (10, pivot, WEB),
            "moving": (25, moving, WEB),
            "guide": (40, top - 4.5, WEB),
        }

    def check(self):
        samples = self.model.sweep()
        s = self.model.spring
        if (
            s.outer * MM > FRAME - 0.4
            or self.model.relaxed * MM - 2 * self.half < s.solid * MM + 2
        ):
            raise SpecError("spring width or solid height")
        bolt = self.stock.shoulder_bolts["s5"]
        for name, (length, grip, web) in self.grip.items():
            reach = length + bolt.thread_length * MM - grip
            if (
                length / MM not in bolt.lengths
                or not length < grip
                or reach < web + self.stock.bolts[bolt.thread].nut[1] * MM
                or reach >= CAM
            ):
                raise SpecError(f"{name} shoulder or thread mismatch")
        if BASE != 2 * self.stock.bearings["625"].width * MM:
            raise SpecError("pivot bearings must fill the base")
        # The fixed guide inner spacer ends at z39.5 plus a 0.5 shim.
        plane = BASE + PILLAR + 2 * LID + FRAME
        if (
            abs(plane + RIM_GAP - 39.5) > 1e-6
            or BASE + PILLAR - (BASE + 0.5 + CAM) < RIM_GAP
        ):
            raise SpecError("cage rubs cam or pulley")
        if (
            self.model.design.pitch * MM / 2
            - self.model.design.line * MM / math.sqrt(2)
            - self.seat / 2
            < 2
        ):
            raise SpecError("thin groove root")
        if not (
            9 <= self.offset <= 12 and 94 <= self.span <= 110 and 3 <= self.half <= 6
        ):
            raise SpecError("outside fixture mounting envelope")
        if self.offset - 8.4 < 0.5:
            raise SpecError("eccentric nut pockets interfere")
        head = self.stock.bolts["m4"].head[0] * MM / 2
        if self.span / 2 + self.bridge_holes[0][0] <= 9 + head:
            raise SpecError("bridge screw hits guide post")
        rim = (
            self.model.design.pitch * MM / 2
            - self.model.design.line * MM / math.sqrt(2)
            + 2.5
        )
        if rim >= self.span / 2 - 22:
            raise SpecError("guide rim reaches cage")
        obstacles = [(x, y, 4.5) for x, y in self.cage_holes] + [
            (x, y, head) for x, y in self.bridge_holes
        ]
        for sample in samples:
            c, sine = math.cos(sample.angle), math.sin(sample.angle)
            dx, dy = self.offset * (c - 1), -self.offset * sine
            if abs(dx) + 5 >= COVER_SLOT / 2 or abs(dx) + self.radius >= 11.3:
                raise SpecError("moving axle touches cover or frame")
            if any(
                math.hypot(x - dx, y - dy) <= head + rim for x, y in self.cage_holes
            ):
                raise SpecError("moving rim touches frame screw")
            for x, y, radius in obstacles:
                # Inverse rotation about the eccentric pivot. Distance to
                # the rectangular cam envelope includes its swinging corners.
                u = (x + self.offset) * c - y * sine
                v = (x + self.offset) * sine + y * c
                gap = math.hypot(
                    max(-7 - u, u - self.offset - 7, 0), max(abs(v) - 7, 0)
                )
                if gap <= radius:
                    raise SpecError("eccentric touches post or bridge screw")


class Plate:
    """One separately printable blank with named through holes and recesses."""

    def __init__(self, name, corner, size):
        self.name = name
        self.steps = []
        self.box(name, corner, size)

    def add(self, kind, name, **dims):
        op = (
            {"operation": "cut", "targets": [self.name]}
            if self.steps
            else {"operation": "new", "body_name": self.name}
        )
        self.steps.append(
            {"command": "solid." + kind, "params": {"name": name, **dims, **op}}
        )

    def box(self, name, corner, size):
        self.add(
            "box", name, corner=corner, length=size[0], width=size[1], height=size[2]
        )

    def hole(self, name, xy, dia, z=-1, height=60):
        self.add("cylinder", name, base=[*xy, z], diameter=dia, height=height, axis="Z")

    def bolts(self, points):
        for i, xy in enumerate(points):
            self.hole(f"{self.name} bolt {i + 1}", xy, 4.5)


def plates(r: Rig):
    r.check()
    left, right = -r.span / 2, r.span / 2
    bottom = r.pocket - 15
    base = Plate("backplate", [left - 46, bottom, 0], [r.span + 66, 36 - bottom, BASE])
    base.hole("pivot bearing pair", [-r.offset, 0], r.seat)
    for i, x in enumerate((left, right)):
        base.hole(f"guide thread {i}", [x, 0], 4.5)
        base.hole(f"guide shoulder {i}", [x, 0], 5.3, 4.5)
        base.hole(f"guide nut relief {i}", [x, 0], 11, -1, 2)
    base.bolts(
        r.cage_holes
        + r.bridge_holes
        + [(left - 30, -r.model.design.pitch * MM / 2 + 7)]
        + [(x, y) for x in (left - 38, right + 12) for y in (bottom + 8, 28)]
    )
    yield base
    cam = Plate("eccentric", [-r.offset - 7, -7, 0], [r.offset + 14, 14, CAM])
    for i, x in enumerate((-r.offset, 0)):
        cam.hole(f"axle {i}", [x, 0], 4.5)
        cam.box(
            f"nut trap {i}",
            [x - 3.65, -4.2, WEB if i == 0 else -1],
            [7.3, 8.4, CAM - WEB + 1],
        )
    yield cam
    top = r.radius + r.half
    seat = -top - SHOE
    for name, z in (("spring-frame", FRAME), ("cover", LID)):
        p = Plate(name, [-22, r.pocket - 8, 0], [44, top + 18 - r.pocket, z])
        p.bolts(r.cage_holes)
        if name == "cover":
            p.box(
                "axle window",
                [-COVER_SLOT / 2, -r.half - 6, -1],
                [COVER_SLOT, 2 * r.half + 12, z + 2],
            )
        else:
            p.box("follower and shoe", [-11.3, seat, -1], [22.6, top - seat, z + 2])
            p.box(
                "spring channel",
                [-8.65, r.pocket, -1],
                [17.3, seat - r.pocket + 1, z + 2],
            )
        yield p
    yield Plate("shoe", [-11, 0, 0], [SHOE_WIDTH, SHOE, 16])
    yield Plate("preload-pad", [0, 0, 0], [16.5, 16, 2])
    bridge = Plate("encoder-bridge", [-r.offset - 28, -13, 0], [56, 26, 4])
    bridge.bolts(r.bridge_holes)
    yield bridge
    coupon = Plate("seat-coupon", [0, 0, 0], [66, 23, 5])
    for i in range(3):
        coupon.hole(f"fit {i}", [11 + 22 * i, 11.5], r.seat + (i - 1) * 0.1)
    coupon.hole("small end mark", [2.5, 2.5], 2)
    yield coupon


def revolved(points):
    part = mf.Manifold.revolve(mf.CrossSection([points]), quality=128).to_mesh()
    return trimesh.Trimesh(part.vert_properties[:, :3], part.tri_verts)


def round_parts(r: Rig):
    # Profiles run from bore to outer rim and back. V flanks print at 45 degrees.
    d = r.model.design
    root = d.pitch * MM / 2 - d.line * MM / math.sqrt(2)
    bore = r.seat / 2
    yield (
        "pulley",
        3,
        revolved([(bore, 0), (root + 2.5, 0), (root, 2.5), (root + 2.5, 5), (bore, 5)]),
    )
    for name, n, outer, inner, h in (
        ("guide-post", 2, 18, 5.3, 29.5),
        ("frame-post", 6, 9, 4.5, PILLAR),
        ("bridge-post", 2, 9, 4.5, BRIDGE),
        ("anchor", 1, 12, 4.5, 35),
    ):
        yield (
            name,
            n,
            revolved([(inner / 2, 0), (outer / 2, 0), (outer / 2, h), (inner / 2, h)]),
        )
    # Adhesive fit over rotating head, 1.5 mm web, flush diametric magnet.
    head_d, head_h = (x * MM for x in r.stock.shoulder_bolts["s5"].head)
    socket = head_d / 2 + 0.1
    depth = head_h + 1.5
    lip = depth + MAGNET[1]
    magnet = MAGNET[0] / 2 + 0.1
    yield (
        "magnet-cap",
        1,
        revolved(
            [
                (socket, 0),
                (6, 0),
                (6, lip),
                (magnet, lip),
                (magnet, depth),
                (0, depth),
                (0, head_h),
                (socket, head_h),
            ]
        ),
    )


def calibration(model: Sensor, path: Path):
    samples = model.sweep(240)
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "clockwise_deg",
                "counts_from_level",
                "tension_N",
                "released_mm",
                "spring_length_mm",
                "N_per_count",
                "line_N_per_mm",
            ]
        )
        for i, s in enumerate(samples):
            a, b = samples[max(0, i - 1)], samples[min(len(samples) - 1, i + 1)]
            dt = b.tension - a.tension
            scale = model.design.counts / math.tau
            row = [
                math.degrees(s.angle),
                s.angle * scale,
                s.tension,
                s.released * MM,
                s.spring_length * MM,
                dt / ((b.angle - a.angle) * scale),
                dt / ((b.released - a.released) * MM),
            ]
            writer.writerow([round(x, 6) for x in row])


def exploded(r: Rig, parts: dict[str, trimesh.Trimesh], path: Path):
    """Separate print layers along the bolt axes, keeping the original XY datums."""
    scene = trimesh.Scene()
    blue, teal, gold, gray = "#46658e", "#179b92", "#faad40", "#adbcca"

    def place(name, z, x=0, y=0, color=blue):
        mesh = parts[name].copy()
        if name == "magnet-cap":
            mesh.apply_transform(
                trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0])
            )
        if name == "preload-pad":
            mesh.apply_transform(
                trimesh.transformations.rotation_matrix(-math.pi / 2, [1, 0, 0])
            )
            mesh.apply_translation([0, 0, 16])
        mesh.visual.face_colors = trimesh.visual.color.hex_to_rgba(color)
        mesh.apply_translation([x, y, z])
        scene.add_geometry(mesh, node_name=f"{len(scene.geometry) + 1} {name}")

    place("encoder-bridge", -45)
    for x, y in r.bridge_holes:
        place("bridge-post", -34, x, y, gray)
    place("magnet-cap", -12, -r.offset, 0, gold)
    place("backplate", 0)
    place("eccentric", 17, color=gold)
    for x, y in r.cage_holes:
        place("frame-post", 17, x, y, gray)
    place("cover", 35, color=teal)
    place("spring-frame", 48)
    place("shoe", 48, 0, -r.radius - SHOE, gold)
    place("preload-pad", 48, -8.25, r.pocket, gold)
    # The preload pad prints flat and stands on edge inside the channel.
    place("cover", 79, color=teal)
    for x in (-r.span / 2, r.span / 2):
        place("guide-post", 25, x, 0, gray)
    place("anchor", 25, -r.span / 2 - 30, -r.model.design.pitch * MM / 2 + 7, gray)
    for x in (-r.span / 2, 0, r.span / 2):
        place("pulley", 94, x, 0, gold)
    scene.apply_scale(1 / MM)
    scene.export(path)


def write(folder: Path, rig: Rig):
    folder.mkdir(parents=True, exist_ok=True)
    paths = []
    parts = {}

    def export(name, n, m):
        if not m.is_volume or m.body_count != 1:
            raise SpecError(f"invalid printable solid: {name}")
        path = folder / f"{name}-x{n}.stl"
        parts[name] = m.copy()
        m.apply_translation(-m.bounds[0])
        m.export(path)
        paths.append(path)

    for plate in plates(rig):
        export(
            plate.name, 2 if plate.name == "cover" else 1, jig_mesh.mesh(plate.steps)
        )
        if plate.name == "backplate":
            script = folder / "backplate.json"
            script.write_text(json.dumps({"commands": plate.steps}, indent=2) + "\n")
            paths.append(script)
    for name, n, part in round_parts(rig):
        export(name, n, part)
    view = folder / "exploded.glb"
    exploded(rig, parts, view)
    paths.append(view)
    table = folder / "ideal.csv"
    calibration(rig.model, table)
    paths.append(table)
    archive = folder / "tendon-rig.zip"
    with ZipFile(archive, "w", ZIP_DEFLATED) as out:
        for path in paths:
            out.write(path, path.name)
        out.write(Path("hardware/tendon.md"), "assembly.md")
    return archive


def main():
    rig = Rig(sensor(), catalog.load())
    print(write(Path("build/tendon"), rig))


if __name__ == "__main__":
    main()
