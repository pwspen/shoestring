"""Helical test groove and springs for the mesh outputs. The CAD interchange
script keeps the corresponding simpler root and spring envelopes.
"""

import itertools
import math

import numpy as np
from manifold3d import Manifold as M
from manifold3d import Mesh

from robot.arm.bank.cartridge import helix
from robot.arm.spec import SpecError


def strand(points, radius):
    """Capped circular wire along a smooth path, transported normal frame."""
    points = np.asarray(points)
    tangent = np.gradient(points, axis=0)
    tangent /= np.linalg.norm(tangent, axis=1)[:, None]
    normal = np.zeros_like(points)
    seed = np.eye(3)[np.argmin(abs(tangent[0]))]
    for i, t in enumerate(tangent):
        seed = seed - t * (seed @ t)
        normal[i] = seed = seed / np.linalg.norm(seed)
    side = np.cross(tangent, normal)
    n = 16
    a = np.arange(n) * math.tau / n
    rings = points[:, None, :] + radius * (
        normal[:, None, :] * np.cos(a)[None, :, None]
        + side[:, None, :] * np.sin(a)[None, :, None]
    )
    ids = np.arange(len(points) * n).reshape(-1, n)
    a, b = ids[:-1].ravel(), np.roll(ids[:-1], -1, axis=1).ravel()
    strips = np.vstack(
        (np.stack((a, b, a + n), axis=1), np.stack((b, b + n, a + n), axis=1))
    )

    def cap(row):
        return [[row[0], i, j] for i, j in itertools.pairwise(row)]

    mesh = Mesh(
        rings.reshape(-1, 3).astype("f"),
        np.vstack((strips, cap(ids[0][::-1]), cap(ids[-1]))).astype("I"),
    )
    return M(mesh)


def pin(x, y, z, r, h):
    return M.cylinder(h, r, quality=48).translate((x, y, z))


def grooved(l, root, height, turns, beta):
    """Cut the same helical drum at the requested axial and angular phase."""
    half = l.width / 2
    horn = l.servo.horn
    assert horn
    blank = pin(0, 0, -half, l.radius + 0.25, l.width) - pin(
        0, 0, -half - 1, horn.diameter * 500 + 0.1, l.width + 2
    )
    blank = blank.rotate((90, 0, 0)).translate((l.spindle, 0, height))
    # Lead out slightly beyond the end positions. In the mandrel frame
    # phi=0 corresponds to the -V tangent of the underwound line.
    extra = 0.1
    spiral = helix(
        l.radius, l.lead, l.turns + 2 * extra, beta - math.tau * (turns + extra)
    )
    centre = np.array([l.spindle, 0, height])
    groove = (
        np.column_stack(
            (-spiral[:, 0], l.walk / 2 + l.lead * extra - spiral[:, 2], spiral[:, 1])
        )
        + centre
    )
    cutter = strand(groove, l.line * 0.54)
    # Relieve the flanks on both sides for the changing approach angle.
    for offset in (-0.21, 0.21):
        cutter += strand(groove + [0, offset, 0], l.line * 0.54)
    drum = (root + blank) - cutter
    # Tangential cuts can leave a zero-volume mesh fragment at a groove lip.
    pieces = [part for part in drum.decompose() if abs(part.volume()) > 1e-8]
    if len(pieces) != 1 or drum.volume() <= root.volume():
        raise SpecError("invalid test groove")
    return pieces[0]
