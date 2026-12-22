"""Generate the isolated V0 finger print kit, assembly and cutaway."""

from math import cos, radians, sin
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np
import trimesh

from robot.arm.bank.detail import strand
from robot.arm.finger import strap_cad as c
from robot.arm.finger import strap_route as route

OUT = Path("build/finger-v0")
PETG = "496681"
TPU = "17aa98"
RETURN = "f68a3d"
LINE = "e3b127"
STEEL = "aab9c6"


def pieces():
    yield "coupon/block", c.coupon().rotate((180, 0, 0))
    yield "coupon/lever", c.coupon_eye()
    yield "coupon/clamp", c.clamp_coupon().rotate((90, 0, 0))
    yield "PETG/foot", c.foot()
    yield "PETG/clamp-cap", c.cap().rotate((-90, 0, 0))
    yield "PETG/root-fork", c.frame().rotate((180, 0, 0))
    for tip, name in enumerate(("proximal", "distal")):
        yield f"PETG/{name}", c.link(tip).rotate((180, 0, 0))
        yield f"TPU/{name}-pad", c.sleeve(tip).rotate((90, 0, 0))
    yield "PETG/bushing", c.spacer()
    yield "PETG/stop", c.disc(0, 0, 1.4, 6.1)


def mesh(solid):
    m = solid.to_mesh()
    return trimesh.Trimesh(m.vert_properties[:, :3], m.tri_verts)


def filament(a, b, angle, lane):
    # The free portion wraps a circular knuckle. Show the uncompressed stock
    # through each grip, with the inboard tails cut short on the shared link.
    t = np.linspace(0, angle, 65 if angle else 1)
    path = [
        (a, c.BACK, lane),
        *[(c.BACK * sin(v), c.BACK * cos(v), lane) for v in t],
        (
            b * cos(angle) + c.BACK * sin(angle),
            c.BACK * cos(angle) - b * sin(angle),
            lane,
        ),
    ]
    return strand(path, c.FILAMENT / 2)


def mounting_screw(x):
    return (
        c.pin((x, 0), 500 * c.M3.diameter, -11.8, 4.2)
        + c.pin((x, 0), 500 * c.M3.head[0], 4.2, 4.2 + 1000 * c.M3.head[1])
        + c.hexagon(c.M3, x, 0, -10.8, 2.4)
    )


def clamp_screw(x):
    shaft = c.pin((0, 0), 500 * c.M3.diameter, -4, 12)
    head = c.pin((0, 0), 500 * c.M3.head[0], 12, 12 + 1000 * c.M3.head[1])
    nut = c.hexagon(c.M3, 0, 0, -3.4, 2.4).rotate((0, 0, 30))
    return (shaft + head + nut).rotate((-90, 0, 0)).translate((x, 0, 0))


def fastener(bolt, x, y, start, length):
    head, height = np.multiply(bolt.head, 1000)
    return (
        c.pin((x, y), head / 2, start, start + height)
        + c.pin((x, y), 500 * bolt.diameter, start - length, start)
        + c.hexagon(bolt, x, y, -start - 1000 * bolt.nut[1], 1000 * bolt.nut[1])
    )


def assembly(root, tip, twin=False):
    yield "foot", "839aaf", c.foot()
    for x in c.POST:
        yield f"mount{-x}", STEEL, mounting_screw(x)
    yield "base", PETG, c.frame()
    for i, (angle, station) in enumerate(zip((root, tip), (0, c.PITCH), strict=True)):

        def place(m, turn=0, station=station, base=root * i):
            return (
                m.rotate((0, 0, -turn)).translate((station, 0, 0)).rotate((0, 0, -base))
            )

        a, b = c.TIP_SEATS if i else c.ROOT_SEATS
        for side, (x, turn) in enumerate(((a, 0), (b, angle))):
            yield f"cap{i}{side}", PETG, place(c.cap(x), turn)
            yield f"clamp{i}{side}", STEEL, place(clamp_screw(x), turn)
        # Keep 0.35 mm past each inner clamp, clear of the adjacent grip.
        lo = a - c.GRIP - 0.35 if i else -62
        hi = 31.5 if i else b + c.GRIP + 0.35
        yield (
            f"return{i}",
            RETURN,
            place(filament(lo, hi, radians(angle), c.LANE if i else -c.LANE)),
        )
        if i and twin:
            yield "extra", RETURN, place(filament(lo, hi, radians(angle), -c.LANE))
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


def section(part, color, height=0):
    lines = []
    for polygon in part.slice(height).to_polygons():
        lines.append("M" + " ".join(f"{x:.3f},{-y:.3f}" for x, y in polygon) + "Z")
    return f'<path fill="#{color}" fill-rule="evenodd" d="{" ".join(lines)}"/>'


def clamp_view():
    """Look along the two grooves, with the table side on the left."""
    solids = [(c.clamp_coupon(), PETG), (c.cap(), PETG), (clamp_screw(0), STEEL)]
    view = "".join(section(body.rotate((0, 90, 0)), color) for body, color in solids)
    for z in (-c.LANE, c.LANE):
        view += (
            f'<circle cx="{z}" cy="{-c.BACK}" r="{c.FILAMENT / 2}" fill="#{RETURN}"/>'
        )
    return (
        '<text x="83" y="83" fill="#18354a" font-size="5" font-family="sans-serif">Clamp · two lanes</text>'
        f'<g transform="translate(103,120) scale(2.1)">{view}</g>'
    )


def export_view(root, tip, name):
    scene = trimesh.Scene()
    cuts = []
    returns = []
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
        if color == RETURN:
            returns.append(
                section(part, color, -c.LANE if label == "return0" else c.LANE)
            )
        elif label == "foot":
            cuts.append(section(part, "dbe5ed", c.BED + 2))
        else:
            cuts.append(section(part, color))
    scene.export(OUT / f"{name}.glb")
    return "".join(cuts + returns)


def check_motion():
    """Check each joint in isolation so either neighbour can be blocked."""
    for tip, limit in enumerate((c.ROOT, c.BEND)):
        fixed = (
            c.frame()
            if not tip
            else (c.link(False) + c.sleeve(False)).translate((-c.PITCH, 0, 0))
        )
        a, b = c.TIP_SEATS if tip else c.ROOT_SEATS
        fixed += c.cap(a) + clamp_screw(a)
        if not tip:
            fixed += c.foot()
        moving = c.link(tip) + c.sleeve(tip) + c.disc(c.TRACK, 0, 1.4, 6.1)
        moving += c.cap(b) + clamp_screw(b)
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
            f'<g transform="translate({[80, 254, 406][i]},42)">{drawing}</g>'
        )
    svg = OUT / "section.svg"
    svg.write_text(
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 460 147" width="1380" height="441"><rect width="460" height="147" fill="#f4f7fa"/>'
        '<g font-family="sans-serif" font-weight="bold" fill="#18354a" font-size="5">'
        '<text x="8" y="12">01  /  Straight</text><text x="181" y="12">02  /  Ø40 mm grasp</text>'
        '<text x="332" y="12">03  /  Full curl</text></g>'
        '<g font-family="sans-serif" font-size="5" fill="#18354a">'
        + "".join(
            f'<rect x="9" y="{79 + i * 10}" width="6" height="6" fill="#{color}"/><text x="19" y="{84 + i * 10}">{label}</text>'
            for i, (color, label) in enumerate(
                [
                    (PETG, "PETG skeleton"),
                    (TPU, "95A contact pads"),
                    (RETURN, "1.75 mm raw TPU"),
                    (LINE, "2 mm UHMWPE"),
                    (STEEL, "Steel fasteners"),
                ]
            )
        )
        + "</g>"
        + clamp_view()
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
