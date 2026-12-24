"""Two split sockets in bench coordinates. X follows the tube, Z points up."""

import math
from dataclasses import dataclass
from functools import cache

import numpy as np
from manifold3d import Manifold as M

from robot.arm import catalog
from robot.arm.routing import unit
from robot.arm.spec import CameraSocket, SpecError

X, Y, Z = np.eye(3)


def block(size, center):
    return M.cube(size, center=True).translate(center)


def along_x(diameter, length, start):
    return (
        M.cylinder(length, diameter / 2, quality=64)
        .rotate([0, 90, 0])
        .translate(start * X)
    )


@cache
def clamp(s):
    """Tube bottoms at X=0. Outer cheek on +Y captures a standard hex nut."""
    bolt = catalog.load().bolts["m2"]
    tube = catalog.load().cameras
    bore = tube.tube_od + s.allowance
    head, height = bolt.head
    flat, thick = bolt.nut
    pocket = thick + s.nut_play
    w = s.width
    radius = (flat + s.nut_play) / math.sqrt(3)
    if (
        w not in bolt.lengths
        or not 0 < tube.tube_id < tube.tube_od
        or not s.slit < s.vent < tube.tube_od
        or s.bolt_height - radius <= bore / 2
        or s.bolt_height + radius >= s.top
        or min(s.base, w / 2) <= bore / 2
        or not 0 < s.allowance < s.slit
        or s.seat <= 2 * radius
        or pocket >= w / 2 - s.slit / 2
    ):
        raise SpecError("camera socket: check bolt length, nut clearance and wall")
    depth = s.seat + s.stop
    middle = (s.seat - s.stop) / 2
    if not bore < s.barrel <= 2 * s.base or s.ear <= 2 * radius:
        raise SpecError("camera socket wall or ear too small")
    # Wrap the bore in a continuous shell, with a wide flat and local pinch ears.
    land = block([depth, s.flat, s.base / 2], [middle, 0, -s.base * 0.75])
    body = M.batch_hull([along_x(s.barrel, depth, -s.stop), land])
    body += block([s.ear, w, s.top - bore / 2], [s.seat / 2, 0, (s.top + bore / 2) / 2])
    body -= along_x(bore, depth, 0)
    # Full length slit opens into the bore and the smaller vent through the end stop.
    body -= along_x(s.vent, depth * 2, -depth)
    body -= block([depth * 2, s.slit, 2 * s.top], [middle, 0, s.top])
    center = s.seat / 2 * X + s.bolt_height * Z

    def cross(d, length, y, facets=32):
        return (
            M.cylinder(length, d / 2, quality=facets)
            .rotate([-90, 0, 0])
            .translate(center + y * Y)
        )

    body -= cross(bolt.clearance, 2 * w, -w)
    body -= cross(2 * radius, 2 * pocket, w / 2 - pocket, 6)
    screw = cross(head, height, -w / 2 - height) + cross(bolt.diameter, w, -w / 2)
    nut = cross(2 * flat / math.sqrt(3), thick, w / 2 - pocket, 6) - cross(
        bolt.diameter, w, 0
    )
    return body, screw, nut


@dataclass
class Pair:
    socket: CameraSocket
    start: np.ndarray
    rotation: np.ndarray
    length: float
    head_side: int

    @classmethod
    def between(cls, s, start, end, up, head_side=-1):
        direction = np.subtract(end, start)
        length = round(
            np.linalg.norm(direction), 3
        )  # choose stock cuts to the nearest mm
        if length <= 2 * s.seat:
            raise SpecError("camera tube must span two socket depths")
        x = unit(np.asarray(direction))
        y = unit(np.cross(up, x))
        return cls(
            s,
            np.asarray(start),
            np.column_stack([x, y, np.cross(x, y)]),
            length,
            head_side,
        )

    def at(self, x, y=0, z=0):
        return self.start + self.rotation @ np.array([x, y, z])

    def world(self, m):
        return m.transform(np.column_stack((self.rotation, self.start)))

    def bench(self, m):
        r = self.rotation.T
        return m.transform(np.column_stack((r, -r @ self.start + self.socket.base * Z)))

    def shoulder(self, tip):
        s = self.socket
        x = self.length if tip else -s.stop
        # A full annular landing behind each stop, integral with its flange.
        return self.world(along_x(s.barrel, s.stop, x))

    def parts(self, root, tip):
        """The print at each end includes its arm or camera attachment."""
        tube = catalog.load().cameras
        body, screw, nut = clamp(self.socket)
        parts = {
            "tube": (
                self.world(
                    along_x(tube.tube_od, self.length, 0)
                    - along_x(tube.tube_id, self.length, 0)
                ),
                "293540",
            )
        }
        for side, attachment, color in (
            ("root", root, "218b9c"),
            ("tip", tip, "ef893c"),
        ):
            for name, m in (("socket", body), ("bolt", screw), ("nut", nut)):
                if self.head_side > 0:
                    m = m.mirror(Y)
                if side == "tip":
                    m = m.mirror(X).translate(self.length * X)
                m = self.world(m)
                if name == "socket":
                    # The gussets meet the socket at its stop. Keep both the seating
                    # bore and flexure split free of material from the union.
                    s = self.socket
                    cutter = along_x(tube.tube_od + s.allowance, s.seat, 0)
                    cutter += block(
                        [s.seat + 2 * s.stop, s.slit, s.top * 2], [s.seat / 2, 0, s.top]
                    )
                    if side == "tip":
                        cutter = cutter.mirror(X).translate(self.length * X)
                    m += attachment - self.world(cutter)
                parts[f"{side} {name}"] = (m, color if name == "socket" else "ccd6de")
        return parts
