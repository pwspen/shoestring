"""Trial hardware. PCB measurements start at top left as viewed from the lens."""

from dataclasses import dataclass

import numpy as np
from manifold3d import Manifold as M
from scipy.spatial.transform import Rotation

from robot.arm import catalog, tool
from robot.arm.routing import unit
from robot.arm.vision.sockets import Pair

X, Y, Z = np.eye(3)
FRAME = "218b9c"
SLED = "ef893c"
DARK = "243549"
GLASS = "45d7ff"
METAL = "ccd6de"


def box(at, size):
    return M.cube(size, center=True).translate(at)


def disk(at, d, h):
    return M.cylinder(h, d / 2, quality=32, center=True).translate(at)


def bar(a, b, width):
    return M.batch_hull([M.sphere(width / 2, 12).translate(p) for p in (a, b)])


@dataclass
class Mount:
    eye: np.ndarray
    axis: np.ndarray
    exit: np.ndarray
    parts: dict
    pair: Pair

    lead: np.ndarray | None = None

    def shapes(self):
        return [(k, m) for k, (m, _) in self.parts.items()]


def uvc(arm, pinch, sign, distance):
    """Slide along a fixed 45° axis. Barrel front is the provisional optical centre."""
    v = arm.vision
    c = catalog.load().cameras
    w, h, t = c.pcb
    diameter, height = c.barrel
    inset, top = c.lens_inset
    # Local X points left when viewing the lens (local Y down, Z outward).
    u = w / 2 - inset
    n = unit(X - sign * Z)
    eye = pinch - distance * n
    # Viewed from the lens, the plug exits towards hand -Y before yaw.
    rot = np.column_stack((np.cross(n, Y), -Y, n))
    pcb = eye - height * n
    mat = np.column_stack((rot, pcb))
    center = np.array([u, h / 2 - top, -t / 2])
    board = box(center, c.pcb)
    for x, y in c.holes:
        board -= disk([w - inset - x, y - top, -t / 2], c.hole_diameter, 2 * t)
    _, cy, cz = c.connector
    plug = np.array([u, h - top - cy / 2, cz / 2])
    back = -t - v.pad
    # A tab overlaps the slotted cheek at the short end of the backing plate.
    web, r = v.web, v.rib
    tab = -top - web
    sled = box([u, h / 2 - top + r / 2, back - web / 2], [w, h + r, web])
    sled += box([0, tab, back - web / 2], [w, 2 * web, r])
    sled += box([u, h - top + r / 2, back / 2], [r, r, -back])
    wire = np.array([u, h - top + r / 2, cz / 2])
    # Relief sleeve envelope, hole follows the wire.
    relief = (
        (disk([0, 0, 0], r, r) - disk([0, 0, 0], v.lead_od, 2 * r))
        .rotate([90, 0, 0])
        .translate(wire)
    )
    parts = {
        "board": (board, "1b2637"),
        "plug": (box(plug, c.connector), "f2ead5"),
        "barrel": (disk(height * Z / 2, diameter, height), DARK),
        "glass": (disk(height * Z, diameter * 0.77, t / 4), GLASS),
        "bond": (box(center - (t + v.pad) / 2 * Z, [w, h, v.pad]), METAL),
        "tray": (sled, SLED),
        "relief": (relief, METAL),
    }
    parts = {k: (m.transform(mat), color) for k, (m, color) in parts.items()}
    # Rail in XZ, cut along n. End centres allow the full slide.
    y = top + 2 * web + web / 2

    def stud(d):
        return pinch - (d + height - back + web / 2) * n + y * Y

    a, b = map(stud, v.slide)
    bolt = catalog.load().bolts["m3"]

    def slot(d, thickness):
        return M.batch_hull(
            [
                disk([0, 0, 0], d, thickness).rotate([90, 0, 0]).translate(p)
                for p in (a, b)
            ]
        )

    rail = slot(r * 1.5, web) - slot(bolt.clearance, web * 2)
    screw = (
        disk([0, 0, 0], r, web).rotate([90, 0, 0]).translate(stud(distance) + web * Y)
    )
    half = arm.tripod.pattern / 2
    plate = tool.face(arm.tripod) + arm.fingers.plate
    at = np.array([plate + web / 2, -half, sign * half])
    foot = box(at + sign * r * Z + v.pad / 2 * Y, [web, r, 3 * r]) - disk(
        [0, 0, 0], bolt.clearance, 2 * web
    ).rotate([0, 90, 0]).translate(at)
    start = at + sign * r * 2 * Z + v.pad * Y
    # Stay on the back side of the slot, clear of the moving screw.
    end = b - n * r * 2
    yaw = Rotation.from_euler("z", v.yaw, degrees=True)

    def turn(p):
        return pinch + yaw.apply(p - pinch)

    transform = np.column_stack((yaw.as_matrix(), turn(np.zeros(3))))
    pin = (
        disk([0, 0, 0], bolt.diameter, web * 2)
        .rotate([90, 0, 0])
        .translate(stud(distance) - Y * web / 2)
    )
    parts["lock"] = (screw + pin, METAL)
    parts = {k: (m.transform(transform), color) for k, (m, color) in parts.items()}
    s = v.socket
    tube = Pair.between(
        s,
        np.array(s.hand_start) * [1, 1, sign],
        sign * Z,
        -Y,
        s.hand_length,
        head_side=sign,
    )
    root = tube.at(-s.stop, 0, -s.stop)
    tip = tube.at(tube.length + s.stop, 0, -s.stop)
    anchor = foot + bar(start, root, r - v.pad)
    slide = (
        rail.transform(transform)
        + bar(tip, turn(end), r)
        + bar(turn(end), turn(b - n * r * 0.87), r - v.pad)
    )
    parts.update(tube.parts(anchor, slide))
    return Mount(
        turn(eye), yaw.apply(n), turn(pcb + rot @ wire), parts, tube, yaw.apply(-Y)
    )


def depth(arm, pinch, station, heads):
    """Guide-mounted return boom. Origin on the shaft axis at elbow X."""
    v = arm.vision
    c = catalog.load().cameras
    x, r, clock = station
    phi = np.radians(clock)
    radial = np.cos(phi) * Z + np.sin(phi) * Y
    eye = x * X + r * radial
    axis = unit(pinch + (arm.links["forearm"].length + v.approach) * X - eye)
    right = unit(np.cross(radial, axis))
    up = np.cross(axis, right)
    mat = np.column_stack((right, up, axis, eye))
    w, h, t = c.depth
    spacing, edge, bore = c.depth_ear
    first, pitch, d1, d2 = c.depth_ports
    # Assume the second window is the receiver. Confirm on the module.
    top = first + pitch
    ears = box([0, top - h / 2, -t + v.web / 2], [w, h, v.web])
    tray = box([0, top - h / 2, -t - v.web / 2], [w, h, v.web])
    for sign in (-1, 1):
        centre = [sign * spacing / 2, top - h + edge, -t]
        ears -= disk(centre, bore, 5 * v.web)
        tray -= disk(centre, catalog.load().bolts["m3"].clearance, 5 * v.web)
    case = box([0, top - h / 2 + edge, -t / 2], [w, h - 2 * edge, t])
    parts = {
        "case": (case, DARK),
        "ears": (ears, METAL),
        "emitter": (disk(pitch * Y, d1, v.pad), GLASS),
        "receiver": (disk(0 * Z, d2, v.pad), GLASS),
    }
    parts = {k: (m.transform(mat), color) for k, (m, color) in parts.items()}
    # Two guide shoe tabs share the existing upper station screws.
    web, width = v.web, v.rib
    root = np.mean(heads, axis=0) + Z * width * 2
    shoe = M()
    for head in heads:
        foot = head + X * web / 2
        shoe += box(foot + Z * width, [web, width - v.pad, 3 * width]) - disk(
            0 * X, catalog.load().bolts["m3"].clearance, web * 2
        ).rotate([0, 90, 0]).translate(foot)
        shoe += bar(foot + Z * 2 * width, root, width)
    back = eye - (t + web + width) * axis + (top + width * 1.5) * up
    s = v.socket
    start = np.array(s.depth_start)
    direction = back + width * (3 * X + Y + Z) - start
    tube = Pair.between(s, start, direction, np.cross(Z, direction), s.depth_length)
    anchor = shoe + bar(root, tube.at(-s.stop, 0, -s.stop), width)
    shelf = tray.transform(mat)
    tip = tube.at(tube.length + s.stop, 0, -s.stop)
    attach = back - 2 * width * up + (width - web) * axis
    shelf += bar(tip, back, width) + bar(back, attach, width)
    parts.update(tube.parts(anchor, shelf))
    plug = eye + right * (w / 2 + width / 2) - t / 2 * axis
    parts["USB envelope"] = (
        box([w / 2 + width / 2, 0, -t / 2], [width] * 3).transform(mat),
        METAL,
    )
    return Mount(eye, axis, plug + width / 2 * right, parts, tube)
