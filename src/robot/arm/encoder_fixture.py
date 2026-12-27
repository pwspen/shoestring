"""Slip-in XDrive cradle, rear housing reference and printable stand-off trials.

All coordinates in mm. The Mini stays at its own origin. The motor approaches
from negative Z as the interchangeable shoes get thinner.
"""

import json
from dataclasses import asdict
from math import cos, pi, sin
from pathlib import Path
from types import SimpleNamespace
from zipfile import ZIP_DEFLATED, ZipFile

import manifold3d as mf
import trimesh

from . import bench, spec, xdrive_cad
from .bench_cad import Part

ROOT = Path("build/xdrive-bracket")
MM = bench.MM
M = bench.MOTOR
B = bench.BOLT
P = bench.STOCK.xdrive_mini
F = spec.load().encoder_fixture
D = SimpleNamespace(**{k: v * MM for k, v in asdict(F).items() if k != "shoes"})
E = SimpleNamespace(**{k: v * MM for k, v in P.estimates.items()})
SHOES = tuple(v * MM for v in F.shoes)
X, Y = P.width * 500, P.depth * 500
# Use the two rear housing pairs nearest +/-Y. Clock the wire exit between rails.
PATTERN = M.housing_holes
ANGLE = pi / PATTERN.count
BX, BY = PATTERN.circle * 500 * sin(ANGLE), PATTERN.circle * 500 * cos(ANGLE)
HX, HY = E.pitchX / 2, E.pitchY / 2
HEIGHT = (P.plate + P.spacer) * MM + E.pcb + E.headHeight + D.cushion
SIGNS = (-1, 1)
TEAL = "#138881"
GOLD = "#f2a344"
GRAPHITE = "#404958"


class Print(Part):
    def outline(self, points, z, thickness):
        shape = mf.CrossSection([points]).extrude(thickness).translate((0, 0, z))
        feature = self._feature(shape, "web", False)
        sketch = self.name + " perimeter"
        self._step("sketch.create", plane="XY", offset=z, name=sketch)
        for a, b in zip(points, points[1:] + points[:1]):
            self._step("sketch.line", points=[a, b])
        self._step("sketch.finish")
        self._step("solid.extrude", sketch=sketch, distance=thickness, **feature)


def rail(side, shoe=None):
    """A matched pair stands on the housing rim. Only the thin seat reaches in."""
    name = "Rail" if shoe is None else "Shoe"
    part = Print(f"{name} {side}")
    thick = shoe or D.seat
    z = -D.seat - (shoe or 0)
    inside = X + D.lateral
    outer = inside + D.rail_width
    notch = HX - E.nutFlat / (3**0.5) - D.clearance
    # Leave an open channel for all three fasteners, including the screw tips.
    end = Y + D.lateral + D.rib
    half = [
        (inside, Y + D.lateral),
        (notch, Y + D.lateral),
        (notch, Y - D.shelf),
        (D.lead, Y - D.shelf),
        (D.lead, end),
        (BX - D.rim, BY),
        (BX + D.rim, BY),
        (outer, end + D.rib),
    ]
    # Walk clockwise around the right rail, then mirror the complete profile.
    points = half + [(x, -y) for x, y in reversed(half)]
    if side > 0:
        points.reverse()
    part.outline([(side * x, y) for x, y in points], z, thick)
    for sign in SIGNS:
        pos = (side * BX, sign * BY, z)
        part.round(f"ear {sign}", pos, 2 * D.rim, thick, cut=False)
        part.round(f"M3 {sign}", pos, bench.CLEAR, thick)
    if shoe is not None:
        part.round("motor opening", (0, 0, z), 2 * D.window_radius, thick)
    else:
        # Narrow fences locate only the heatsink. Leave the connector edges open.
        x = inside if side > 0 else -outer
        part.box(
            "spine", (x, -Y, -D.seat), (D.rail_width, 2 * Y, D.seat + D.stop), cut=False
        )
        for sign in SIGNS:
            low = Y + D.lateral if sign > 0 else -end
            start = D.lead if side > 0 else -notch
            part.box(
                f"end stop {sign}",
                (start, low, -D.seat),
                (notch - D.lead, D.rib, D.seat + D.stop),
                cut=False,
            )
    return part


def keeper(side, sign):
    """Flat top is the print bed. One end bears on the rail, the other on foam."""
    part = Print(f"Keeper {side} {sign}")
    r = D.ear / 2
    w = D.toe / 2
    # Taper from the bolt column to a flat landing over the button head.
    pts = [(BX - r, BY), (HX - w, HY), (HX + w, HY), (BX + r, BY)]
    if side * sign < 0:
        pts.reverse()
    part.outline([(side * x, sign * y) for x, y in pts], HEIGHT, D.cap)
    part.round("heel", (side * BX, sign * BY, 0), D.ear, HEIGHT + D.cap, cut=False)
    part.round("pad seat", (side * HX, sign * HY, HEIGHT), D.toe, D.cap, cut=False)
    part.round("M3", (side * BX, sign * BY, 0), bench.CLEAR, HEIGHT + D.cap)
    return part


def dimensions(shoe):
    face = shoe + D.seat
    magnet = M.rear_boss[1] * MM - M.magnet_recess * MM
    sensor = (P.plate + P.spacer - P.encoder) * MM
    engagement = D.bolt - (B.washer[1] * MM + D.cap + HEIGHT + face)
    return {
        "shoe": shoe,
        "plate_above_housing": face,
        "sensor_gap": face + sensor - magnet,
        "boss_clearance": face - M.rear_boss[1] * MM,
        "stud_clearance": face - E.studDrop,
        "thread_engagement": engagement,
    }


def prints(shoe):
    for side in SIGNS:
        yield rail(side), TEAL
        yield rail(side, shoe), GRAPHITE
        for sign in SIGNS:
            yield keeper(side, sign), GOLD


def hardware(shoe):
    """Rear datum envelope only. Covers the full face including the recess."""
    face = -shoe - D.seat
    depth = M.housing[1] * MM
    case = Part("GIM8108 stationary envelope")
    case.round("housing", (0, 0, face - depth), M.housing[0] * MM, depth, cut=False)
    for i, (x, y) in enumerate(
        bench.circle(PATTERN.count, PATTERN.circle * 500, ANGLE)
    ):
        case.round(
            f"rear thread {i}",
            (x, y, face - PATTERN.depth * MM),
            B.diameter * MM,
            PATTERN.depth * MM,
        )
    yield case, "#444c5a"
    boss = Part("Rotor keepout")
    boss.round(
        "sweep", (0, 0, face), M.rear_boss[0] * MM, M.rear_boss[1] * MM, cut=False
    )
    yield boss, "#b77565"
    for side in SIGNS:
        for sign in SIGNS:
            pos = side * BX, sign * BY
            top = HEIGHT + D.cap
            washer = Part(f"Washer {side} {sign}")
            washer.round(
                "land", (*pos, top), B.washer[0] * MM, B.washer[1] * MM, cut=False
            )
            washer.round("bore", (*pos, top), bench.CLEAR, B.washer[1] * MM)
            yield washer, xdrive_cad.STEEL
            top += B.washer[1] * MM
            screw = Part(f"M3 {side} {sign}")
            screw.round(
                "shank", (*pos, top - D.bolt), B.diameter * MM, D.bolt, cut=False
            )
            screw.round("head", (*pos, top), B.head[0] * MM, B.head[1] * MM, cut=False)
            yield screw, "#818897"
            pad = Part(f"Insulator {side} {sign}")
            pad.round(
                "compressed",
                (side * HX, sign * HY, HEIGHT - D.cushion),
                E.head,
                D.cushion,
                cut=False,
            )
            yield pad, "#b8d3e3"


def assembly(shoe):
    data = xdrive_cad.script()
    commands = data["commands"]
    for name, items in [
        ("Printed fixture", prints(shoe)),
        ("Bench reference", hardware(shoe)),
    ]:
        names = []
        for item, color in items:
            commands.extend(item.commands)
            commands.append(
                {
                    "command": "appearance.assign",
                    "params": {"bodies": [item.name], "color": color},
                }
            )
            names.append(item.name)
        commands.extend(
            [
                {
                    "command": "component.create",
                    "params": {"name": name, "activate": False},
                },
                {
                    "command": "component.move_bodies",
                    "params": {"component": name, "bodies": names},
                },
            ]
        )
    commands.extend(
        [
            {
                "command": "browser.visibility",
                "params": {"folder": "sketches", "visible": False},
            },
            {"command": "view.fit", "params": {}},
        ]
    )
    return data


def check_fit(shoe):
    trial = dimensions(shoe)
    if (
        trial["stud_clearance"] + 1e-6 < D.clearance
        or trial["boss_clearance"] < D.clearance
    ):
        raise ValueError("Raise the cradle to clear the screw tips and rotor")
    if (
        not B.diameter * MM
        <= trial["thread_engagement"]
        <= PATTERN.depth * MM - D.clearance
    ):
        raise ValueError("Change the M3 length for this stack")
    if (
        HX - E.nutFlat / 3**0.5 - D.clearance <= D.lead
        or HY + E.nutFlat / 3**0.5 > Y + D.lateral
    ):
        raise ValueError("Check fastener channel against the actual nut pattern")
    return trial


def bed(objects):
    """Two print jobs: eight components to start, then four optional shoes."""
    x = y = row = 0
    for obj in sorted(objects, key=lambda m: -m.extents[1]):
        if x + obj.extents[0] > spec.load().trio.print_volume[0] - 2 * D.rib:
            x = 0
            y += row + D.rib
            row = 0
        obj.apply_translation((x, y, 0))
        row = max(row, obj.extents[1])
        x += obj.extents[0] + D.rib
    result = trimesh.util.concatenate(objects)
    if any(result.extents > spec.load().trio.print_volume):
        raise ValueError("Fixture exceeds the print bed")
    return result


def write():
    ROOT.mkdir(parents=True, exist_ok=True)
    paths = []
    table = [check_fit(shoe) for shoe in SHOES]
    first = []
    extra = []
    for shoe in SHOES:
        folder = ROOT / f"{shoe:.1f}mm"
        folder.mkdir(exist_ok=True)
        path = folder / "assembly.json"
        path.write_text(json.dumps(assembly(shoe)) + "\n")
        paths.append(path)
        for item, _ in prints(shoe):
            if shoe != SHOES[0] and not item.name.startswith("Shoe"):
                continue
            obj = item.mesh()
            if item.name.startswith("Keeper"):
                obj.apply_transform(
                    trimesh.transformations.rotation_matrix(pi, (1, 0, 0))
                )
            obj.apply_translation(-obj.bounds[0])
            parent = folder if item.name.startswith("Shoe") else ROOT
            path = parent / (item.name.replace(" ", "_") + ".stl")
            (first if shoe == SHOES[0] else extra).append(obj)
            obj.export(path)
            paths.append(path)
    for filename, objects in (("start.stl", first), ("adjust.stl", extra)):
        path = ROOT / filename
        bed(objects).export(path)
        paths.append(path)
    path = ROOT / "gaps.json"
    path.write_text(
        json.dumps(
            [{k: round(v, 4) for k, v in row.items()} for row in table], indent=2
        )
        + "\n"
    )
    paths.append(path)
    with ZipFile(ROOT / "fixture.zip", "w", ZIP_DEFLATED) as archive:
        archive.write(
            Path(__file__).parents[3] / "hardware" / "encoder-fixture.md",
            "instructions.md",
        )
        for path in paths:
            archive.write(path, path.relative_to(ROOT))
    print(ROOT / "fixture.zip")


if __name__ == "__main__":
    write()
