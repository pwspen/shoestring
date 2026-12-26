"""Installed fork in mm. Sweep the already printed rotor about the fixed axle."""

from functools import cache

import numpy as np
import shapely
from manifold3d import Manifold as M
from manifold3d import Mesh, OpType
from scipy import ndimage

from robot.arm import integrated, spec

from . import check, links
from .fork_clamps import place
from .layout import TUBE, ZERO, D, P, pin


@cache
def original(name):
    data = integrated.archive()
    vertices = data[name] * 1000
    vertices[:, 0] -= D
    return M(Mesh(vertices, data[name + "_faces"].astype("uint32")))


@cache
def moving():
    arm = spec.active()
    d = integrated.drive(arm)
    tube = links.along(
        P.fore_seat,
        0,
        TUBE,
        arm.tube.length * 1000 - arm.split.rear * 1000 - P.fore_seat,
    ).translate((0, -d.fore_offset, 0))
    # The installed cut stock and distal hardware continue beyond the local grid.
    bolts = [
        pin(P.fore_seat + s, -d.fore_offset - links.PINCH, -16, 5, 32)
        for s in links.STATIONS
    ]
    return [
        original("drum"),
        tube,
        *bolts,
        *(d.anchor(s).knot().rotate((0, 0, -ZERO)) for s in (-1, 1)),
    ]


def cord(side, fold):
    d = integrated.drive(spec.active())
    return check.strand(d, (fold - ZERO) / 360, side).translate((-d.span, 0, 0))


@cache
def swept_distance():
    """Polar maximum of moving occupancy. For a fixed point test angle minus fold."""
    pitch = 0.5
    step = 0.5
    length = P.support_seat + P.socket
    front, width = P.fork_space
    height = P.fork_flat
    theta = np.deg2rad(np.arange(0, 360, step))[None, :]
    radius = np.arange(0, np.hypot(length, width) + 6, pitch)[:, None]
    x, y = radius * np.cos(theta), radius * np.sin(theta)
    layers = np.arange(0, height + 4 + pitch, pitch)
    polar = np.zeros((*x.shape, len(layers)), dtype=bool)
    for part in moving():
        for i, h in enumerate(layers):
            for sign in (1, -1):
                layer = np.zeros_like(x, bool)
                for path in part.slice(sign * (h + pitch / 2)).to_polygons():
                    layer ^= shapely.contains_xy(shapely.Polygon(path), x, y)
                polar[:, :, i] |= layer
    first, last = -round(P.rotor_fold / step), round(P.extension / step)
    count = last - first + 1
    swept = ndimage.maximum_filter1d(polar, count, axis=1, mode="wrap")
    swept = np.roll(swept, -(first + count // 2), axis=1)
    # Allow assembly from +X with the rotor at zero fold.
    low = np.array([-length - 4, -width - 4, 0])
    high = np.array([front + 4, width + 4, height + 4])
    i, j = np.mgrid[low[0] : high[0] + pitch : pitch, low[1] : high[1] + pitch : pitch]
    ri = np.rint(np.hypot(i, j) / pitch).astype(int)
    angle = np.rint(np.degrees(np.arctan2(j, i)) / step).astype(int) % len(theta[0])
    insert = np.maximum.accumulate(polar[ri, angle], axis=0)
    mask = swept[ri, angle] | insert
    distance = ndimage.distance_transform_edt(~mask) * pitch

    return distance, low, high, pitch


def swept_region():
    distance, low, high, pitch = swept_distance()

    # Leave sampling margin at the rim. Restore exact spacer lands separately.
    def sdf(x, y, z):
        a, b = round((x - low[0]) / pitch), round((y - low[1]) / pitch)
        k = round(abs(z) / pitch)
        if not (
            0 <= a < distance.shape[0]
            and 0 <= b < distance.shape[1]
            and k < distance.shape[2]
        ):
            return -1.0
        return float(distance[a, b, k])

    half = M.level_set(sdf, (*low, *high), 1, level=P.fork_gap + 0.65).simplify(0.08)
    return half + half.mirror((0, 0, 1))


def gauges(part):
    """Check both clamp tool directions and the assembly paths on the finished surface."""
    from .layout import AXLE, box

    def clear(label, tool):
        if (part ^ tool).volume() > 1e-4:
            raise ValueError(f"Blocked {label}")

    arm = spec.active()
    d = integrated.drive(arm)
    clear("tube", links.along(-d.span, 0, TUBE, d.span - P.support_seat))
    clear("axle", pin(0, 0, -50, AXLE.diameter / 2, 100))
    clear("spacer insertion", box(20, 0, -links.FRONT, 52, 12, 2 * links.FRONT))
    for side in (-1, 1):
        clear("knot", d.anchor(side).insertion())

    lift_off = (P.nut_slot_height - links.NUT_HEIGHT) / 2
    slide = links.nut_tool(links.NUT_FLATS, links.NUT_HEIGHT).translate(
        (0, 0, lift_off)
    )
    for label, tool in [
        ("nut entry", slide),
        ("driver", pin(0, 0, -50, 5.5, 50 - links.NUT_SEAT - 0.01)),
        ("M4 screw", pin(0, 0, -links.NUT_SEAT, 2, 25)),
    ]:
        for gauge in place(tool):
            clear(label, gauge)
    with np.load(integrated.ARCHIVE.with_name("lift01.npz")) as data:
        lift = data["lift"]
        floor = float(lift[:, 2].min() * 1000)
        contact = np.isclose(lift[:, 2] * 1000, floor, atol=1e-4)
        if (
            np.ptp(lift[contact, 0]) * 1000 < P.fork_land[0]
            or abs(floor + P.fork_flat) > 1e-4
        ):
            raise ValueError("Check lift alignment land")
    if abs(part.bounding_box()[2] - floor) > 1e-4:
        raise ValueError("Fork and lift do not share the alignment plane")
    length, width = P.fork_land
    pad = box(-P.support_seat - P.socket / 2, 0, -P.fork_flat, length, width, 1)
    if (pad - part).volume() > 1e-4:
        raise ValueError("Incomplete alignment land")


def sweep(part, folder):
    """Independent solid checks including unclipped drum, knots, tube and screws."""
    from .envelope import screws

    fixed = part
    hardware = M.batch_boolean(list(screws()), OpType.Add)
    rows = []
    parts = moving()
    for angle in np.arange(-P.extension, P.rotor_fold + 0.01, 0.5):
        local = fixed.rotate((0, 0, -angle))
        tools = hardware.rotate((0, 0, -angle))
        gaps = [local.min_gap(obj, 5) for obj in parts]
        lines = [cord(s, angle) for s in (-1, 1)]
        rows.append(
            [
                angle,
                *gaps,
                min(fixed.min_gap(line, 5) for line in lines),
                min(tools.min_gap(obj, 5) for obj in parts),
            ]
        )
    labels = "fold,drum,tube,front_bolt,rear_bolt,knot_a,knot_b,strands,hardware"
    np.savetxt(folder / "clearance.csv", rows, delimiter=",", header=labels)
    gaps = np.array(rows)[:, 1:]
    if gaps.min() < P.fork_gap:
        raise ValueError(f"Fork clearance {gaps.min():.3f} mm")
    return dict(zip(labels.split(",")[1:], gaps.min(axis=0).tolist(), strict=True))
