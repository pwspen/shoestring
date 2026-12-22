"""Generate the isolated V0 finger print kit, assembly and cutaway."""

from math import cos, radians, sin
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np
import trimesh
from manifold3d import CrossSection

from robot.arm.bank.detail import strand
from robot.arm.finger import strap_cad as c
from robot.arm.finger import strap_route as route

OUT = Path("build/finger-v0")
PETG = "496681"
TPU = "17aa98"
STRAP = "f68a3d"
LINE = "e3b127"
STEEL = "aab9c6"
# relaxed centre distance, width. Width tunes return without changing preload strain.
TRIALS = {"root": [(64, 3), (64, 4.8), (62, 3)], "tip": [(40, 4.8), (40, 3), (39, 4.8)]}


def pieces():
    yield "coupon/block", c.coupon().rotate((180, 0, 0))
    yield "coupon/lever", c.coupon_eye()
    yield "PETG/base", c.frame().rotate((180, 0, 0))
    for tip, name in enumerate(("proximal", "distal")):
        yield f"PETG/{name}", c.link(tip).rotate((180, 0, 0))
        yield f"TPU/{name}-pad", c.sleeve(tip).rotate((90, 0, 0))
    yield "PETG/bushing", c.spacer()
    yield "PETG/stop", c.disc(0, 0, 1.4, 6.1)
    for joint, variants in TRIALS.items():
        for i, (length, width) in enumerate(variants):
            yield f"TPU/{joint}-{i + 1}", c.strap(length, width)


def mesh(solid):
    m = solid.to_mesh()
    return trimesh.Trimesh(m.vert_properties[:, :3], m.tri_verts)


def strip(a, b, angle, width):
    # Loaded position, nominal constant section around the moving knuckle.
    t = np.linspace(0, angle, 33 if angle else 1)

    def edge(r):
        return [
            (a, c.EYE + r),
            *[((c.SPOOL + 0.6 + r) * sin(v), (c.SPOOL + 0.6 + r) * cos(v)) for v in t],
            (
                b * cos(angle) + (c.EYE + r) * sin(angle),
                (c.EYE + r) * cos(angle) - b * sin(angle),
            ),
        ]

    side = (
        CrossSection([edge(-0.6) + edge(0.6)[::-1]])
        .extrude(width)
        .translate((0, 0, -width / 2))
    )
    return (
        side
        + c.disc(a, c.EYE, 1.85, width / 2)
        + c.disc(b, c.EYE, 1.85, width / 2).rotate((0, 0, -np.degrees(angle)))
    )


def fastener(bolt, x, y, start, length):
    head, height = np.multiply(bolt.head, 1000)
    return (
        c.pin((x, y), head / 2, start, start + height)
        + c.pin((x, y), 500 * bolt.diameter, start - length, start)
        + c.hexagon(bolt, x, y, -start - 1000 * bolt.nut[1], 1000 * bolt.nut[1])
    )


def assembly(root, tip):
    yield "base", PETG, c.frame()
    for i, (angle, station) in enumerate(zip((root, tip), (0, c.PITCH), strict=True)):

        def place(m, turn=0, station=station, base=root * i):
            return (
                m.rotate((0, 0, -turn)).translate((station, 0, 0)).rotate((0, 0, -base))
            )

        a, b = c.TIP_SEATS if i else c.ROOT_SEATS
        yield f"return{i}", STRAP, place(strip(a, b, radians(angle), [3, 4.8][i]))
        yield f"pivot{i}", STEEL, place(fastener(c.M3, 0, 0, c.HALF, 16))
        yield f"bushing{i}", PETG, place(c.spacer())
        yield f"stop{i}", PETG, place(c.disc(c.TRACK, 0, 1.4, 6.1), angle)
        yield f"link{i}", PETG, place(c.link(i), angle)
        yield f"pad{i}", TPU, place(c.sleeve(i), angle)
        yield (
            f"screw{i}",
            STEEL,
            place(fastener(c.M2, 22 if i else c.PITCH / 2, -0.5, 5.8, 14), angle),
        )
    a = radians(root)
    b = radians(root + tip)

    def rotate(v):
        return np.array([[cos(v), -sin(v)], [sin(v), cos(v)]])

    end = np.array([c.PITCH, 0]) @ rotate(a)
    path = np.vstack(
        (
            [-74, 1000 * (route.R - route.B)],
            route.path(a) * 1000,
            end + route.path(radians(tip)) * 1000 @ rotate(a),
            end + [c.TIP + 3, 1000 * (route.R - route.B)] @ rotate(b),
        )
    )
    cord = strand(np.column_stack((path, np.zeros(len(path)))), c.CORD)
    yield "cord", LINE, cord


def export_view(root, tip, name):
    scene = trimesh.Scene()
    cuts = []
    parts = list(assembly(root, tip))
    if name == "wrap":
        center = c.PITCH - 32 * np.tan(radians(tip / 2))
        parts.insert(
            0, ("object", "d0dce6", c.disc(center, -32, 20, 15).rotate((0, 0, -root)))
        )
    for label, color, part in parts:
        m = mesh(part)
        m.visual.face_colors = list(bytes.fromhex(color)) + [255]
        scene.add_geometry(m.apply_scale(0.001), node_name=label)
        lines = []
        for p in part.slice(0).to_polygons():
            lines.append("M" + " ".join(f"{x:.3f},{-y:.3f}" for x, y in p) + "Z")
        cuts.append(
            f'<path fill="#{color}" fill-rule="evenodd" d="{" ".join(lines)}"/>'
        )
    scene.export(OUT / f"{name}.glb")
    return "".join(cuts)


def check_motion():
    """Check each joint in isolation so either neighbour can be blocked."""
    for tip, limit in enumerate((c.ROOT, c.BEND)):
        fixed = (
            c.frame()
            if not tip
            else (c.link(False) + c.sleeve(False)).translate((-c.PITCH, 0, 0))
        )
        moving = c.link(tip) + c.sleeve(tip) + c.disc(c.TRACK, 0, 1.4, 6.1)
        for degree in range(int(limit) + 1):
            child = moving.rotate((0, 0, -degree))
            path = route.path(radians(degree)) * 1000
            cord = strand(np.column_stack((path, np.zeros(len(path)))), c.CORD)
            # Ignore sub-micron faceting on nominally tangent surfaces.
            if (
                max(
                    (fixed ^ child).volume(),
                    (fixed ^ cord).volume(),
                    (child ^ cord).volume(),
                )
                > 0.001
            ):
                raise ValueError(f"Interference at joint {tip}, {degree} degrees")


def main():
    check_motion()
    OUT.mkdir(parents=True, exist_ok=True)
    files = []
    for name, solid in pieces():
        m = mesh(solid)
        m.apply_translation(-m.bounds[0])
        file = OUT / f"{name}.stl"
        file.parent.mkdir(exist_ok=True)
        m.export(file)
        check = trimesh.load_mesh(file)
        if not check.is_volume or check.body_count != 1:
            raise ValueError(name)
        files.append(file)
    drawings = []
    for i, (a, b, label) in enumerate(
        [(0, 0, "open"), (38, 65, "wrap"), (c.ROOT, c.BEND, "closed")]
    ):
        drawing = export_view(a, b, label)
        files.append(OUT / f"{label}.glb")
        drawings.append(
            f'<g transform="translate({[80, 254, 406][i]},31)">{drawing}</g>'
        )
    svg = OUT / "section.svg"
    svg.write_text(
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 460 137" width="1380" height="411"><rect width="460" height="137" fill="#f4f7fa"/>'
        '<g font-family="sans-serif" font-weight="bold" fill="#18354a" font-size="5">'
        '<text x="8" y="12">01  /  Straight</text><text x="181" y="12">02  /  Ø40 mm grasp</text>'
        '<text x="332" y="12">03  /  Full curl</text></g>'
        '<g font-family="sans-serif" font-size="5" fill="#18354a">'
        + "".join(
            f'<rect x="9" y="{65 + i * 10}" width="6" height="6" fill="#{color}"/><text x="19" y="{70 + i * 10}">{label}</text>'
            for i, (color, label) in enumerate(
                [
                    (PETG, "PETG skeleton"),
                    (TPU, "95A contact pads"),
                    (STRAP, "TPU returns"),
                    (LINE, "2 mm UHMWPE"),
                    (STEEL, "Steel fasteners"),
                ]
            )
        )
        + "</g>"
        + "".join(drawings)
        + "</svg>"
    )
    pending = OUT / "finger-v0.zip.tmp"
    with ZipFile(pending, "w", ZIP_DEFLATED) as z:
        for file in [*files, svg]:
            z.write(file, file.relative_to(OUT))
        z.write("hardware/finger-v0.md", "assembly.md")
    pending.replace(OUT / "finger-v0.zip")


if __name__ == "__main__":
    main()
