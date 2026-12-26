"""Matched external helical tangents and printed wheels. mm, motor face Z=0."""

from dataclasses import dataclass
from math import acos, cos, degrees, pi, sin, sqrt, tau

import manifold3d as mf
import numpy as np
import trimesh

from robot.arm import bench
from robot.arm.bench_axle import AXLE

LINE = 1000 * bench.spec.load().capstan.cord
RADIUS = 25
DISTANCE = 180
SPAN = sqrt(DISTANCE**2 - RADIUS**2)
LEAD = 2.7
ANGLE = acos(-RADIUS / DISTANCE)
LENGTH = 40
REAR = 8
FACE = 38
MID = (REAR + FACE) / 2
# Upper and lower tangents meet on the far side after two full turns each.
HALF_WRAP = 2 + (pi - ANGLE) / tau
LIMIT = 0.28  # Beyond the widest mechanical stops
GROOVE = 1.1
COLLAR_START = FACE + AXLE.spacer
SHAFT_END = COLLAR_START + AXLE.collar + 0.5
AXIS = 69
M4 = bench.STOCK.bolts["m4"]
CLEAR = M4.clearance * 1000
SLOT = M4.nut[0] * 1000 + 0.3
DEPTH = M4.nut[1] * 1000 + 0.4


def box(x, y, z, w, h, d):
    """Box centred laterally, starting at z."""
    return mf.Manifold.cube((w, h, d)).translate((x - w / 2, y - h / 2, z))


def pin(x, y, z, r, h, quality=96):
    return mf.Manifold.cylinder(h, r, quality=quality).translate((x, y, z))


def groove_tool(radius, a, z, *, wall=0, flare=0, groove=GROOVE):
    """Sweep a round cutter, optionally extending the mouth into an open U."""
    phase = np.arange(20) * tau / 20
    r = radius + groove * np.cos(phase)
    axial = groove * np.sin(phase)
    if wall:
        # Flare is the axial widening per mm above pitch on each flank.
        phase = np.linspace(pi / 2, 3 * pi / 2, 18)
        r = radius + np.r_[wall + 1, groove * np.cos(phase), wall + 1]
        mouth = groove + flare * (wall + 1)
        axial = np.r_[mouth, groove * np.sin(phase), -mouth]
    vertices = np.stack([r * np.cos(a), r * np.sin(a), z + axial], axis=-1)
    i = np.arange((len(a) - 1) * 20)
    j = i + 1 - 20 * (i % 20 == 19)
    edges = np.arange(1, 19)
    caps = np.column_stack([edges * 0, edges, edges + 1])
    triangles = np.vstack(
        [
            np.column_stack([i, j, i + 20]),
            np.column_stack([j, j + 20, i + 20]),
            caps,
            caps + (len(a) - 1) * 20,
        ]
    )
    mesh = trimesh.Trimesh(vertices.reshape(-1, 3), triangles, process=False)
    mesh.fix_normals()
    return mf.Manifold(mf.Mesh(mesh.vertices.astype("f"), mesh.faces.astype("uint32")))


@dataclass(frozen=True)
class Track:
    side: int  # upper +1, lower -1
    wheel: int  # 1 pinion, 2 drum

    two_line: bool = False

    @property
    def lead(self):
        return 2.5 if self.two_line else LEAD

    @property
    def radius(self):
        return RADIUS * self.wheel

    @property
    def direction(self):
        return self.side if self.wheel == 1 else -self.side

    def turns(self, output):
        """Output in revolutions CCW. Positive rotation winds the top pinion."""
        return (
            (2.5 if self.two_line else HALF_WRAP) if self.wheel == 1 else 0.5
        ) + self.direction * output * 2 / self.wheel

    def point(self, turns):
        # Phase the drum groove so the span continues at the helix slope.
        drop = (self.wheel - 1) * SPAN * self.lead / (tau * RADIUS)
        z = MID - self.side * (HALF_WRAP * LEAD + drop)
        if self.two_line:
            z = LENGTH / 2 + self.side * (6 - drop)
        angle = self.side * ANGLE + self.direction * tau * turns
        return angle, z + self.direction * self.lead * self.wheel * turns

    def groove(self):
        if self.two_line and self.wheel == 1:
            t = np.linspace(-2 * LIMIT, 2.5, 481)
        elif self.wheel == 1:
            # Continue past the midpoint to the opposite moving tangent.
            t = np.linspace(-2 * LIMIT, 2 * (HALF_WRAP + LIMIT), 1001)
        else:
            t = np.linspace(-LIMIT, self.turns(0), 181)
        a, z = self.point(t[:, None])
        return groove_tool(self.radius, a, z)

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


def pinion_blank():
    # Rounded outer lips and 45 degree ramps print motor face down.
    profile = [(0, 0)]

    def round_lip(z, start, end):
        for angle in np.deg2rad(np.linspace(start, end, 9)):
            profile.append((RADIUS + 2 + cos(angle), z + sin(angle)))

    round_lip(1, -90, 0)
    round_lip(MID - 14, 0, 45)
    offset = 14 - 2 - sqrt(2)
    profile.extend([(RADIUS, MID - offset), (RADIUS, MID + offset)])
    round_lip(MID + 14, -45, 0)
    round_lip(LENGTH - 1, 0, 90)
    profile.append((0, LENGTH))
    return mf.Manifold.revolve(mf.CrossSection([np.array(profile)]), quality=360)


def pinion(two_line=False):
    if two_line:
        body = pin(0, 0, 0, RADIUS, LENGTH, quality=360)
        for side in (-1, 1):
            track = Track(side, 1, True)
            body -= track.groove()
            body -= track.port()
    else:
        body = pinion_blank() - Track(1, 1).groove()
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


def collar_access():
    # Radial hex key from the top before installing the lever.
    return (
        pin(0, 0, 0, 2.75, 25)
        .rotate((-90, 0, 0))
        .translate((0, 0, COLLAR_START + AXLE.collar / 2))
    )


def drum(two_line=False):
    body = pin(0, 0, REAR, 2 * RADIUS, FACE - REAR, quality=360)
    for side in (-1, 1):
        track = Track(side, 2, two_line)
        body -= track.groove()
        body -= track.port()
    # Opposed outer race shoulders. Insert the front bearing via the open saddle.
    body += clamp(False)
    body -= pin(0, 0, REAR - 1, AXLE.seat, AXLE.width + 1)
    body -= pin(0, 0, REAR, 9, FACE - REAR)
    body -= pin(0, 0, FACE - AXLE.width, AXLE.seat, AXIS)
    body -= collar_access()
    for s in (-1, 1):
        body -= pin(s * 37 * cos(pi / 9), 37 * sin(pi / 9), REAR - 1, 4.45, 15)
        for y in (-25, 25):
            body -= pin(s * 18, y, REAR - 1, 9, FACE - REAR + 2)
        body -= pin(s * 23, 0, REAR - 1, 9, 19)
    # Ticks along the front rim, long marks every 15 degrees.
    for degree in range(-95, 96, 5):
        length = 8 if degree == 0 else 5 if degree % 15 == 0 else 2.7
        body -= box(0, 50 - length / 2, FACE - 0.7, 0.8, length + 1, 1).rotate(
            (0, 0, degree)
        )
    # Witness for a longitudinal ink line on the tube.
    return body - box(19.5, -19, AXIS - 1.2, 4, 2.5, 2)
