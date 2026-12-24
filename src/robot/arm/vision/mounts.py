"""Trial hardware. PCB measurements start at top left as viewed from the lens."""

from dataclasses import dataclass
from functools import lru_cache

import numpy as np
from manifold3d import Manifold as M
from scipy.spatial.transform import Rotation

from robot.arm import catalog, tool
from robot.arm.routing import unit
from robot.arm.vision.sockets import Pair

X, Y, Z = np.eye(3)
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
    """Size a direct tube and one-piece camera shoe for each optical trial."""
    return _uvc(arm.vision, arm.tripod, arm.fingers.plate, tuple(pinch), sign, distance)


@lru_cache(maxsize=32)
def _uvc(v, tripod, thickness, pinch, sign, distance):
    pinch = np.asarray(pinch)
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
    center = np.array([u, h / 2 - top, -t / 2])
    board = box(center, c.pcb)
    for x, y in c.holes:
        board -= disk([w - inset - x, y - top, -t / 2], c.hole_diameter, 2 * t)
    _, cy, cz = c.connector
    plug = np.array([u, h - top - cy / 2, cz / 2])
    back = -t - v.pad
    # A window through the PCB saddle leaves a perimeter for the bonding pad.
    web, r = v.web, v.rib
    sled = box([u, h / 2 - top + r / 2, back - web / 2], [w, h + r, web])
    opening = box([u, h / 2 - top, back], [w - 2 * web, h - 2 * r, 4 * web])
    sled -= opening
    # Deep edge ribs carry cable loads around the open back into the socket.
    for side in (-1, 1):
        offset = u + side * (w - web) / 2
        sled += box([offset, h / 2 - top, back - 1.5 * web], [web, h, web])
    sled += box([u, h - top + r / 2, back / 2], [r, r, -back])
    wire = np.array([u, h - top + r / 2, cz / 2])
    # Open trough and two pass-throughs for lacing. The plug need not pass a closed ring.
    relief = box(wire, [r, r, cz])
    relief += sled
    relief -= box(wire + cz * Z / 2, [v.lead_od + v.pad, 2 * r, 2 * cz + v.pad])
    for side in (-1, 1):
        relief -= box(wire + side * (r / 2 + web / 2) * X, [web, r - web, 4 * r])
    barrel = height - t / 8  # cap glass sits flush on the barrel
    parts = {
        "board": (board, "1b2637"),
        "plug": (box(plug, c.connector), "f2ead5"),
        "barrel": (disk(barrel * Z / 2, diameter, barrel), DARK),
        "glass": (disk(height * Z, diameter * 0.77, t / 4), GLASS),
        "bond": (box(center - (t + v.pad) / 2 * Z, [w, h, v.pad]) - opening, METAL),
    }
    yaw = Rotation.from_euler("z", v.yaw, degrees=True)
    eye = pinch + yaw.apply(eye - pinch)
    pcb = eye - height * yaw.apply(n)
    rot = yaw.as_matrix() @ rot
    mat = np.column_stack((rot, pcb))
    parts = {k: (m.transform(mat), color) for k, (m, color) in parts.items()}
    s = v.socket
    start = np.array(s.hand_start) * [1, 1, sign]
    end = eye + rot @ np.array(s.hand_end)
    tube = Pair.between(s, start, end, -Y, head_side=sign)
    half = tripod.pattern / 2
    plate = tool.face(tripod) + thickness
    rim = half + (tripod.waist if sign > 0 else tripod.socket_od / 2)
    head = np.array([plate + web / 2, -half, sign * half])
    # Seat a return lip on the palm edge to react rotation around the M3.
    pad = head + [0, r / 2, sign * web]
    foot = box(pad, [web, r * 2 - v.pad, r * 2])
    ledge = np.array([plate - web, pad[1], sign * (rim + web * 0.6)])
    lip = box(ledge, [web * 3, r * 2 - v.pad, web])
    root = foot + lip + M.batch_hull([lip, tube.shoulder(False)])
    root -= bolt_path(head, v)
    saddle = relief.transform(mat)
    # Spread the load directly into the board's short edge.
    rib = box([u, r / 2 - top, back - web / 2], [w, r, web]).transform(mat)
    tip = saddle + M.batch_hull([rib, tube.shoulder(True)])
    parts.update(tube.parts(root, tip))
    return Mount(eye, yaw.apply(n), pcb + rot @ wire, parts, tube, yaw.apply(-Y))


def bolt_path(head, v):
    bolt = catalog.load().bolts["m3"]
    bore = disk(0 * X, bolt.clearance, 3 * v.web).rotate([0, 90, 0]).translate(head)
    # Clear both the screw head and the tool approaching from +X.
    recess = disk(0 * X, bolt.head[0] + v.pad, 4 * v.rib).rotate([0, 90, 0])
    return bore + recess.translate(head + X * (v.web / 2 + 2 * v.rib))


def depth(arm, pinch, station, heads):
    """Guide-mounted return boom. Origin on the shaft axis at elbow X."""
    return _depth(
        arm.vision,
        arm.links["forearm"].length,
        tuple(pinch),
        tuple(station),
        tuple(map(tuple, heads)),
    )


@lru_cache(maxsize=16)
def _depth(v, length, pinch, station, heads):
    c = catalog.load().cameras
    x, r, clock = station
    phi = np.radians(clock)
    radial = np.cos(phi) * Z + np.sin(phi) * Y
    eye = x * X + r * radial
    axis = unit(pinch + (length + v.approach) * X - eye)
    right = unit(np.cross(radial, axis))
    up = np.cross(axis, right)
    mat = np.column_stack((right, up, axis, eye))
    w, h, t = c.depth
    spacing, edge, bore = c.depth_ear
    first, pitch, d1, d2 = c.depth_ports
    # Assume the second window is the receiver. Confirm on the module.
    top = first + pitch
    bolt = catalog.load().bolts["m3"]
    head, height = bolt.head
    flat, thick = bolt.nut
    grip = next(d for d in bolt.lengths if d >= v.web * 2 + thick + bolt.pitch)
    ears = M()
    fixings = {}
    # Use only the ear strip. Leave the display, case and plug unobstructed.
    tray = box([0, top - h + edge, -t - v.web / 2], [w, 2 * edge, v.web])
    for sign in (-1, 1):
        centre = [sign * spacing / 2, top - h + edge, -t]
        lug = box(np.array(centre) + v.web * Z / 2, [2 * edge, 2 * edge, v.web])
        ears += lug - disk(centre, bore, 5 * v.web)
        tray -= disk(centre, bolt.clearance, 5 * v.web)
        shank = disk(centre + (v.web - grip / 2) * Z, bolt.diameter, grip)
        cap = disk(centre + (v.web + height / 2) * Z, head, height)
        nut = M.cylinder(thick, flat / np.sqrt(3), quality=6).translate(
            centre - (v.web + thick) * Z
        )
        fixings[f"ear{sign} bolt"] = (cap + shank, METAL)
        fixings[f"ear{sign} nut"] = (nut - shank, METAL)
    case = box([0, top - h / 2 + edge, -t / 2], [w, h - 2 * edge, t])
    parts = {
        **fixings,
        "case": (case, DARK),
        "ears": (ears, METAL),
        "emitter": (disk(pitch * Y + v.pad / 4 * Z, d1, v.pad / 2), GLASS),
        "receiver": (disk(v.pad / 4 * Z, d2, v.pad / 2), GLASS),
    }
    parts = {k: (m.transform(mat), color) for k, (m, color) in parts.items()}
    web, width = v.web, v.rib
    s = v.socket
    start = np.array(s.depth_start)
    end = eye + mat[:, :3] @ np.array(s.depth_end)
    tube = Pair.between(s, start, end, Y)
    root = np.mean(heads, axis=0) + X * web / 2
    span = np.ptp(np.array(heads)[:, 1])
    cross = box(root + Z * width * 1.5, [web, span + width - v.pad, width])
    shoe = M.batch_hull([cross, tube.shoulder(False)])
    for head in heads:
        centre = head + X * web / 2
        # Keep the inner edge clear of the flare. Flange the feet back to
        # the bridge above the head to stiffen the guide feet against bending.
        lug = centre + Z * width / 2
        shoe += box(lug, [web, width - v.pad, 2 * width])
        shoulder = lug + Z * width
        shoe += box(shoulder - X * web / 2, [2 * web, width - v.pad, width])
        shoe -= bolt_path(centre, v)
    # Relieve the back of the wedge over the guide plate, up to the top edge.
    shoe -= box(
        root - X * (width + web / 2) + Z * web / 2,
        [width * 2, span + 4 * width, 2 * width],
    )
    shelf = tray.transform(mat)
    pad = box(
        [0, top - h + edge, -t - web / 2], [spacing - width, 2 * edge, web]
    ).transform(mat)
    shelf += M.batch_hull([pad, tube.shoulder(True)])
    # Keep the ear landing flush. Clear the screw access above and behind it.
    shelf -= box(
        [0, top - h + edge, -t + width], [2 * w, 4 * width, 2 * width]
    ).transform(mat)
    for side in (-1, 1):
        shelf -= disk(
            [side * spacing / 2, top - h + edge, -t - web - width],
            2 * flat / np.sqrt(3) + v.pad,
            2 * width,
        ).transform(mat)
    parts.update(tube.parts(shoe, shelf))
    plug = eye + right * (w / 2 + width / 2) - t / 2 * axis
    parts["USB envelope"] = (
        box([w / 2 + width / 2, 0, -t / 2], [width] * 3).transform(mat),
        METAL,
    )
    return Mount(eye, axis, plug + width / 2 * right, parts, tube)
