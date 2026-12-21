"""Matched external helical tangents and printed wheels. mm, motor face Z=0."""

from dataclasses import dataclass
from math import acos, cos, degrees, pi, sin, sqrt, tau

import manifold3d as mf
import numpy as np
import trimesh

from robot.arm import bench

LINE = 1000 * bench.spec.load().capstan.cord
RADIUS = 25
DISTANCE = 180
SPAN = sqrt(DISTANCE**2 - RADIUS**2)
LEAD = 2.5
ANGLE = acos(-RADIUS / DISTANCE)
LENGTH = 40
REAR = 8
FACE = 30
AXIS = 66
M4 = bench.STOCK.bolts["m4"]
CLEAR = M4.clearance * 1000
SLOT = M4.nut[0] * 1000 + 0.3
DEPTH = M4.nut[1] * 1000 + 0.4


def box(x, y, z, w, h, d):
    """Box centred laterally, starting at z."""
    return mf.Manifold.cube((w, h, d)).translate((x - w / 2, y - h / 2, z))


def pin(x, y, z, r, h):
    return mf.Manifold.cylinder(h, r, quality=96).translate((x, y, z))


@dataclass(frozen=True)
class Track:
    side: int  # upper +1, lower -1
    wheel: int  # 1 pinion, 2 drum

    @property
    def radius(self):
        return RADIUS * self.wheel

    @property
    def direction(self):
        return self.side if self.wheel == 1 else -self.side

    def turns(self, output):
        """Output in revolutions CCW. Positive rotation winds the top pinion."""
        return (
            2.5 if self.wheel == 1 else 0.5
        ) + self.direction * output * 2 / self.wheel

    def point(self, turns):
        # Phase the drum groove so the span continues at the helix slope.
        drop = (self.wheel - 1) * SPAN * LEAD / (tau * RADIUS)
        z = LENGTH / 2 + self.side * (6 - drop)
        angle = self.side * ANGLE + self.direction * tau * turns
        return angle, z + self.direction * LEAD * self.wheel * turns

    def groove(self):
        # Sweep radial/axial circles from beyond the limit to the cord port.
        t = np.linspace(
            self.turns(-self.direction * 0.28),
            self.turns(0),
            481 if self.wheel == 1 else 181,
        )
        a, z = self.point(t[:, None])
        phase = np.arange(20) * tau / 20
        r = self.radius + 1.1 * np.cos(phase)
        vertices = np.stack(
            [r * np.cos(a), r * np.sin(a), z + 1.1 * np.sin(phase)], axis=-1
        )
        i = np.arange((len(t) - 1) * 20)
        j = i + 1 - 20 * (i % 20 == 19)
        edges = np.arange(1, 19)
        caps = np.column_stack([edges * 0, edges, edges + 1])
        triangles = np.vstack(
            [
                np.column_stack([i, j, i + 20]),
                np.column_stack([j, j + 20, i + 20]),
                caps,
                caps + (len(t) - 1) * 20,
            ]
        )
        mesh = trimesh.Trimesh(vertices.reshape(-1, 3), triangles, process=False)
        mesh.fix_normals()
        return mf.Manifold(
            mf.Mesh(mesh.vertices.astype("f"), mesh.faces.astype("uint32"))
        )

    def port(self):
        a, z = self.point(self.turns(0))
        r = self.radius - (4.8 if self.wheel == 1 else 6)
        # Thread from groove to axial passage. Stopper bears against the
        # floor of the counterbore and stays below the flat end face.
        tool = pin(0, 0, r - 0.5, 1.35, 9).rotate((0, 90, 0)).translate((0, 0, z))
        lo, hi = (0, LENGTH) if self.wheel == 1 else (REAR, FACE)
        low = z - 1 if self.side > 0 else lo - 1
        high = hi + 1 if self.side > 0 else z + 1
        tool += pin(r, 0, low, 1.4, high - low)
        tool += pin(r, 0, hi - 5.2 if self.side > 0 else lo - 1, 3.6, 6.2)
        return tool.rotate((0, 0, degrees(a)))


def wheel(index):
    low, high = (0, LENGTH) if index == 1 else (REAR, FACE)
    body = mf.Manifold.cylinder(high - low, index * RADIUS, quality=360).translate(
        (0, 0, low)
    )
    for side in (-1, 1):
        track = Track(side, index)
        body -= track.groove()
        body -= track.port()
    return body


def pinion():
    body = wheel(1)
    pattern = bench.MOTOR.output_holes
    r = pattern.circle * 500
    for x, y in bench.circle(pattern.count, r):
        body -= pin(x, y, -1, bench.CLEAR / 2, 10)
        body -= pin(x, y, bench.SEAT, 4.1, LENGTH)
    for x, y in bench.circle(3, r, pi / 6):
        body -= pin(x, y, -1, 4, 7)
    pitch, d = bench.MOTOR.output_pins
    for x, y in bench.circle(3, pitch * 500, pi / 2):
        body -= pin(x, y, -1, d * 500 + 0.8, 7)
    # Zero witness at twelve o’clock on the outer face.
    body -= box(0, 22, LENGTH - 0.7, 1, 7, 1)
    return body - pin(0, 0, -1, 6.5, LENGTH + 2)


def clamp(cap):
    low = AXIS + 0.5 if cap else FACE - 1
    high = AXIS + 6 if cap else AXIS - 0.5
    body = box(0, 0, low, 66, 40, high - low)
    if cap:
        arch = pin(0, 0, -20, 24, 40).rotate((-90, 0, 0)).translate((0, 0, AXIS))
        body += arch ^ box(0, 0, low, 42, 42, 26)
    for s in (-1, 1):
        for y in (-12, 12):
            body -= pin(s * 26, y, AXIS - 11, CLEAR / 2, 20)
            if not cap:
                body -= box(s * 28, y, AXIS - 9, 13, SLOT, DEPTH)
    tube = (
        pin(0, 0, -22, bench.BORE / 2, 44).rotate((-90, 0, 0)).translate((0, 0, AXIS))
    )
    return body - tube


def drum():
    body = wheel(2)
    # Access window for the sliding axle nut and relief around the web.
    body -= pin(0, 15, REAR - 1, 8, 25)
    body -= box(0, 6, REAR + 3, SLOT, 21, DEPTH)
    body -= pin(0, 0, REAR - 1, CLEAR / 2, 11)
    for s in (-1, 1):
        body -= pin(s * 37 * cos(pi / 9), 37 * sin(pi / 9), REAR - 1, 4.45, 15)
        for y in (-25, 25):
            body -= pin(s * 18, y, REAR - 1, 9, 25)
        body -= pin(s * 23, 0, REAR - 1, 9, 19)
    # Ticks along the front rim, long marks every 15 degrees.
    for degree in range(-95, 96, 5):
        length = 8 if degree == 0 else 5 if degree % 15 == 0 else 2.7
        body -= box(0, 50 - length / 2, FACE - 0.7, 0.8, length + 1, 1).rotate(
            (0, 0, degree)
        )
    # Witness for a longitudinal ink line on the tube.
    return body + clamp(False) - box(19.5, -19, AXIS - 1.2, 4, 2.5, 2)
