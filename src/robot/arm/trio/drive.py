"""One continuous line. Angles measured in the upper-link frame."""

from dataclasses import dataclass
from math import acos, degrees, pi, sqrt, tau

import numpy as np

from robot.arm.bench_drive import groove_tool

from .layout import AXLE, LEAD, LINE, D, P, mount, pin
from .links import along, forearm
from .traction import REFERENCE, limit


@dataclass(frozen=True)
class Drive:
    r: float
    whole: int = 2

    @property
    def angle(self):
        return acos(-self.r / D)

    @property
    def half(self):
        return self.whole / 2 + (pi - self.angle) / tau

    @property
    def drop(self):
        return sqrt(D**2 - self.r**2) * LEAD / (tau * self.r)

    def path(self, side, wheel, t):
        """From neutral tangency towards pinion midpoint or drum knot."""
        direction = side if wheel == 1 else -side
        start = P.band - side * (self.half * LEAD + (wheel - 1) * self.drop)
        return (
            side * self.angle + direction * tau * t,
            start + direction * LEAD * wheel * t,
        )

    def edge(self, side, wheel, q):
        # q in output turns about mid-stroke. The pinion turns twice as far.
        return self.path(side, wheel, side * q * (-2 if wheel == 1 else 1))

    def margins(self):
        # Reserve 0.03 output revolutions for overtravel before a track ends.
        rows = []
        for q in np.linspace(-0.25, 0.25, 181):
            for side in (-1, 1):
                a, z = self.edge(side, 1, q)
                b, w = self.edge(side, 2, q)
                assert abs(a + 2 * tau * q - side * self.angle) < 1e-10
                assert abs(b + tau * q - side * self.angle) < 1e-10
                assert abs(w - z + side * self.drop) < 1e-10
                rows.append(
                    (
                        min(z - P.pinion_back, P.drive_face - z) - LINE / 2,
                        min(P.rim + w, P.front - w) - LINE / 2,
                        360 * (P.neutral_wrap + side * q),
                    )
                )
        return np.min(rows, axis=0)

    def pinion(self):
        depth = P.drive_face - P.pinion_back
        body = mount(pin(0, 0, 0, self.r, depth, quality=360), depth)
        body = body.rotate((0, 180, 0)).translate((0, 0, P.drive_face))
        for z in (P.pinion_back + 1.4, -9):
            body += lip(self.r, z)
        a, z = self.path(1, 1, np.linspace(-0.56, 2 * self.half + 0.56, 901)[:, None])
        return body - groove_tool(self.r, a, z)

    def drum(self, windows=()):
        r = 2 * self.r
        h = P.rim
        body = pin(0, 0, -h, r, h + P.front, quality=360)
        body -= pin(0, 0, -h - 1, r - 6.5, h - 3)
        body += pin(0, 0, -P.rim, 14.5, P.front + P.rim)
        for z in (-h + 1.4, -24, -10, P.front - 1.4):
            body += lip(r, z)
        body -= pin(0, 0, -h - 1, 8, 2 * h + 2)
        for side in (-1, 1):
            body -= pin(
                0,
                0,
                P.front - AXLE.width if side > 0 else -P.rim - 1,
                AXLE.seat,
                AXLE.width + 1,
            )
            a, z = self.path(side, 2, np.linspace(-0.28, P.neutral_wrap, 241)[:, None])
            body -= groove_tool(r, a, z)
            angle, height = self.path(side, 2, P.neutral_wrap)
            port = along(r - 8, height, 1.5, 12)
            well = pin(r - 8, 0, -h - 1 if side > 0 else P.front - 10, 5, 11)
            boss = pin(r - 8, 0, -h, 6.7, h + P.front)
            body += boss.rotate((0, 0, degrees(angle)))
            body -= (port + well).rotate((0, 0, degrees(angle)))
        body = body.rotate((0, 0, -90))
        for x, y, radius in windows:
            body -= pin(x, y, -6, radius, 12)
        return body + forearm()


def lip(r, z):
    from manifold3d import CrossSection, Manifold

    profile = CrossSection.circle(1.3, quality=24).translate((r, z))
    return Manifold.revolve(profile, quality=180)


def select():
    # Include odd numbers of whole turns. In those cases the midpoint
    # of the continuous helix is on the near face of the pinion.
    choices = [Drive(r, n) for r in P.radii for n in range(9)]

    def error(d):
        return abs(
            limit(d.r, 2 * d.half, REFERENCE.preload, REFERENCE.friction)
            - P.slip_target
        )

    for d in sorted(choices, key=error):
        a, b, c = d.margins()
        if min(a, b) >= P.clearance and c > 0:
            return d
    raise ValueError("No track meets the edge and wrap budgets")
