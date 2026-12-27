"""Direct lift pair. Installed XYZ, mm about the lift axis, +Z up."""

from math import cos, sin, sqrt, tau

import numpy as np
from manifold3d import Manifold as M

from .. import bench, catalog
from ..features import X, Y, Z
from .layout import box, housing, pin

STOCK = catalog.load()
BOLT = STOCK.shoulder_bolts["s5"]
THREAD = STOCK.bolts[BOLT.thread]


class Blank:
    """The same additive and cutting features as the editable CAD bodies."""

    def __init__(self, shape=None):
        self.shape = M() if shape is None else shape

    def apply(self, tool, cut):
        if cut:
            self.shape -= tool
        else:
            self.shape += tool

    def box(self, label, center, size, cut=False):
        x, y, z = center
        self.apply(box(x, y, z - size[2] / 2, *size), cut)

    def cylinder(self, label, base, radius, length, axis=Z, cut=False):
        tool = pin(0, 0, 0, radius, length)
        if axis[0]:
            tool = tool.rotate((0, 90 * axis[0], 0))
        elif axis[1]:
            tool = tool.rotate((-90 * axis[1], 0, 0))
        self.apply(tool.translate(tuple(base)), cut)


def slot(body, p, at, side, reach):
    """Slide in along X. The flats bear on the two Z walls."""
    width, depth = np.multiply(THREAD.nut, 1000) + p.play
    back = width / sqrt(3)
    body.box(
        "M4 nut slot",
        at + X * (reach - back) / 2 + side * Y * depth / 2,
        (reach + back, depth, width),
        True,
    )


def clevis(body, p, side, fixed):
    """Outer jaw, hook window and inner jaw share the smooth shoulder."""
    a = Y * side
    r = p.boss
    eye = Z * p.post if fixed else X * p.radius
    outside = p.lane + p.gap / 2 + p.jaw
    seat = outside - p.shoulder
    if (
        p.shoulder / 1000 not in BOLT.lengths
        or p.shoulder <= p.gap + p.jaw
        or p.gap <= 1000 * STOCK.extensions[p.part].wire
        or p.land + 1000 * (THREAD.nut[1] + THREAD.pitch) > 1000 * BOLT.thread_length
    ):
        raise ValueError("Invalid spring pin, hook gap or captive nut stack")
    # Close the fork behind the hook, away from the coil's angular sweep.
    direction = -1 if fixed else 1
    back = direction * X * p.heel
    for start, end in (
        (p.web[0], p.lane - p.gap / 2),
        (p.lane + p.gap / 2, outside),
    ):
        if start > p.lane:
            body.box(
                "heel",
                eye + back + a * (outside - p.shoulder / 2),
                (r, p.shoulder, 2 * r),
            )
        body.box(
            "jaw",
            eye + back / 2 + a * (start + end) / 2,
            (p.heel + 2 * r, end - start, 2 * r),
        )
    body.cylinder(
        "shoulder",
        eye + a * seat,
        (BOLT.shoulder * 1000 + p.play) / 2,
        p.shoulder + 1,
        a,
        True,
    )
    body.cylinder(
        "thread",
        eye + a * (seat + 1),
        THREAD.clearance * 500,
        BOLT.thread_length * 1000 + 2,
        -a,
        True,
    )
    slot(body, p, eye + a * (seat - p.land), -side, p.heel + 2 * r)


def bracket(body, p, side):
    # Same stack as the encoder bridge at the upper two housing holes.
    a = side * Y
    r = p.boss
    start_web, end = p.web
    holes = [(x, z) for x, z in housing() if z > p.root - r]
    flange = p.flange
    body.box(
        "mount",
        a * (p.cheek + flange / 2) + Z * holes[0][1],
        (2 * (abs(holes[0][0]) + r), flange, 1.5 * r),
    )
    for x, z in holes:
        body.cylinder(
            "housing screw",
            x * X + z * Z + a * (p.cheek - 1),
            bench.CLEAR / 2,
            flange + 2,
            a,
            True,
        )
    start = p.cheek + flange - r
    body.box("rib", a * (start + end) / 2 + Z * p.root, (2 * r, end - start, r))
    body.box(
        "drop",
        a * ((start_web + end) / 2) + Z * (p.root + p.post) / 2,
        (2 * r, end - start_web, p.root - p.post + r),
    )
    clevis(body, p, side, True)


def collar(body, arm, side):
    p = arm.trio.direct
    a = Y * side
    eye = X * p.collar_station
    r = p.boss
    d = p.clamp_depth
    w = p.collar_width
    start = p.split / 2
    end = p.rail + 2 * r
    body.box(
        "clamp", eye + a * (start + d) / 2, (w, d - start, p.clamp_pitch + r * 1.5)
    )
    body.box("saddle", eye + a * d, (w, 2 * d - 2 * start, p.clamp_pitch - r))
    body.box("arm", eye + a * (end + d) / 2, (w, end - d, 2 * r))
    run = p.radius - p.collar_station
    body.box(
        "rail",
        eye + X * (run + p.heel) / 2 + a * (p.rail + r),
        (run + p.heel + 2 * r, 2 * r, 2 * r),
    )
    body.cylinder("tube", eye - X * w, arm.tube.outer * 500, w * 2, X, True)
    for sign in (-1, 1):
        bolt = eye + Z * sign * p.clamp_pitch / 2
        body.cylinder("clamp screw", bolt, THREAD.clearance * 500, d + 1, a, True)
        if side < 0:
            slot(
                body,
                p,
                bolt + a * (p.clamp_screw - 1000 * THREAD.nut[1] - 4 * p.play - d),
                side,
                w,
            )
    clevis(body, p, side, False)


def locations(p):
    for side in (-1, 1):
        for fixed in (True, False):
            eye = Z * p.post if fixed else X * p.radius
            head = eye + Y * side * (p.lane + p.gap / 2 + p.jaw)
            yield (
                ("turret" if fixed else "upper_arm"),
                f"anchor {side}",
                head,
                side,
                True,
            )
        yield (
            "upper_arm",
            f"clamp {side}",
            X * p.collar_station + Y * p.clamp_depth + Z * side * p.clamp_pitch / 2,
            1,
            False,
        )


def fastener(body, p, head, side, shoulder):
    a = side * Y
    width, height = np.multiply(BOLT.head if shoulder else THREAD.head, 1000)
    body.cylinder("head", head, width / 2, height, a)
    if shoulder:
        body.cylinder("pin", head, BOLT.shoulder * 500, p.shoulder, -a)
        head = head - a * p.shoulder
    body.cylinder(
        "M4",
        head,
        THREAD.diameter * 500,
        1000 * BOLT.thread_length if shoulder else p.clamp_screw,
        -a,
    )


def nut(p, head, side, shoulder):
    flat, depth = np.multiply(THREAD.nut, 1000)
    top = head - Y * side * (
        p.shoulder + p.land if shoulder else p.clamp_screw - depth - 4 * p.play
    )
    center = top - Y * side * depth / 2
    return center, flat, depth


def coils(arm, angle):
    """Display centerlines in the turret frame, metres. Approximate hook bends."""
    p = arm.trio.direct
    spring = STOCK.extensions[p.part]
    start = Z * p.post
    end = X * p.radius * cos(angle) + Z * p.radius * sin(angle)
    along = (end - start) / np.linalg.norm(end - start)
    normal = np.cross(along, Y)
    r = (spring.outer - spring.wire) * 500
    turns = round((spring.free * 1000 - 2 * p.hook) / (1000 * spring.wire))
    phase = np.linspace(0, tau * turns, turns * 16 + 1)
    middle = np.linspace(start + p.hook * along, end - p.hook * along, len(phase))
    helix = middle + r * (np.cos(phase[:, None]) * normal + np.sin(phase[:, None]) * Y)

    def hook(at, direction):
        t = np.linspace(0, tau * 0.78, 24)[:, None]
        return (
            at
            + normal * r * np.cos(t)
            + direction
            * along
            * (r * (1 - np.sin(t)) - (BOLT.shoulder + spring.wire) * 500)
        )

    path = np.vstack((hook(start, 1)[::-1], helix, hook(end, -1)))
    for side in (-1, 1):
        yield (path + side * p.lane * Y + arm.trio.height * Z) / 1000


def prints(arm):
    for side in (-1, 1):
        body = Blank()
        bracket(body, arm.trio.direct, side)
        yield "turret", f"bracket {side}", body.shape
        body = Blank()
        collar(body, arm, side)
        yield "upper_arm", f"collar {side}", body.shape


def hardware(p):
    for group, name, head, side, shoulder in locations(p):
        body = Blank()
        fastener(body, p, head, side, shoulder)
        yield group, name, body.shape
        center, flat, depth = nut(p, head, side, shoulder)
        hexagon = M.cylinder(depth, flat / sqrt(3), quality=6).rotate((-90, 0, 0))
        hole = pin(0, 0, -1, THREAD.diameter * 500, depth + 2).rotate((-90, 0, 0))
        yield (
            group,
            name + " nut",
            (hexagon - hole).translate(tuple(center - Y * depth / 2)),
        )


def editable(body, arm, key):
    """Emit the matching editable hardware and prints at the component origin."""
    p = arm.trio.direct
    kind, sign, *suffix = key.split()
    if kind == "bracket":
        bracket(body, p, int(sign))
    elif kind == "collar":
        collar(body, arm, int(sign))
    else:
        for group, name, head, side, shoulder in locations(p):
            if group != body.name.split(".")[0] or name != f"{kind} {sign}":
                continue
            if not suffix:
                fastener(body, p, head, side, shoulder)
                return
            center, flat, depth = nut(p, head, side, shoulder)
            ring = np.arange(6) * tau / 6
            points = np.column_stack((np.cos(ring), np.sin(ring))) * flat / sqrt(3)
            body.extrude(
                "M4 nut",
                points + center[[0, 2]],
                -center[1] - depth / 2,
                depth,
                u=X,
                v=Z,
            )
            body.cylinder(
                "thread", center - Y * depth, THREAD.diameter * 500, 2 * depth, Y, True
            )
            return
        raise ValueError(key)


def wire_mesh(path, diameter):
    """Sweep a circular wire with a transported frame along the spring path."""
    import trimesh

    tangents = np.gradient(path, axis=0)
    tangents /= np.linalg.norm(tangents, axis=1)[:, None]
    # Reflections transport the previous normal to the new cross section.
    normal = np.empty_like(path)
    normal[0] = Y
    for i, axis in enumerate(tangents[1:] + tangents[:-1], 1):
        normal[i] = normal[i - 1] - 2 * axis * (axis @ normal[i - 1]) / (axis @ axis)
    n = 10
    angles = tau * np.arange(n) / n
    offset = normal[:, None] * np.cos(angles[:, None]) + np.cross(tangents, normal)[
        :, None
    ] * np.sin(angles[:, None])
    vertices = (path[:, None] + diameter / 2 * offset).reshape(-1, 3)
    a = np.arange(len(vertices) - n)
    b = np.where(a % n == n - 1, a - n + 1, a + 1)
    faces = np.vstack(
        (np.column_stack((a, b, a + n)), np.column_stack((a + n, b, b + n)))
    )
    return trimesh.Trimesh(vertices, faces, process=False)
