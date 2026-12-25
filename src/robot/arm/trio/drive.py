"""One continuous line. Angles measured in the upper-link frame."""

from dataclasses import dataclass
from math import acos, degrees, pi, sqrt, tau

import numpy as np

from robot.arm.bench_drive import groove_tool

from .layout import AXLE, LEAD, LINE, D, P, mount, pin
from .links import along, forearm


@dataclass(frozen=True)
class Drive:
    r: float

    @property
    def angle(self):
        return acos(-self.r / D)

    @property
    def half(self):
        return P.turns + (pi - self.angle) / tau

    @property
    def drop(self):
        return sqrt(D**2 - self.r**2) * LEAD / (tau * self.r)

    def path(self, side, wheel, t):
        """From neutral tangency towards pinion midpoint or drum knot."""
        direction = side if wheel == 1 else -side
        start = -side * (self.half * LEAD + (wheel - 1) * self.drop)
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
                        P.drive_face - abs(z) - LINE / 2,
                        P.rim - abs(w) - LINE / 2,
                        360 * (P.neutral_wrap + side * q),
                    )
                )
        return np.min(rows, axis=0)

    def pinion(self):
        depth = P.drive_face
        body = mount(pin(0, 0, 0, self.r, 2 * depth, quality=360), 2 * depth)
        body = body.rotate((0, 180, 0)).translate((0, 0, depth))
        for s in (-1, 1):
            body += lip(self.r, s * (depth - 1.6))
        a, z = self.path(1, 1, np.linspace(-0.56, 2 * self.half + 0.56, 3001)[:, None])
        return body - groove_tool(self.r, a, z)

    def drum(self):
        r = 2 * self.r
        h = P.rim
        body = pin(0, 0, -h, r, 2 * h, quality=360)
        # Dish both faces around a continuous load-bearing central plate.
        for side in (-1, 1):
            pocket = pin(0, 0, 8, r - 14, h) - pin(0, 0, 7, 18, h + 2)
            body -= pocket if side > 0 else pocket.mirror((0, 0, 1))
            # Rolled edges either side of the round-bottomed tracks.
            for edge in (28, h - 1.4):
                body += lip(r, side * edge)
        body -= pin(0, 0, P.hub, 20, h)
        body -= pin(0, 0, -h - 1, 8, 2 * h + 2)
        for side in (-1, 1):
            body -= pin(
                0,
                0,
                P.hub - AXLE.width if side > 0 else -h - 1,
                AXLE.seat,
                AXLE.width + 1,
            )
            a, z = self.path(side, 2, np.linspace(-0.28, P.neutral_wrap, 241)[:, None])
            body -= groove_tool(r, a, z)
            angle, height = self.path(side, 2, P.neutral_wrap)
            # Short radial throat opens into a finger-accessible face well.
            port = along(r - 9, height, 1.5, 13)
            port += pin(r - 9, 0, -h - 1 if side > 0 else h - 10, 5.5, 11)
            body -= port.rotate((0, 0, degrees(angle)))
        # Collar rotates independently. Clock its screw to the access tunnel.
        body -= along(0, P.hub + AXLE.spacer + AXLE.collar / 2, 3, r + 5).rotate(
            (0, 0, 180)
        )
        return body.rotate((0, 0, -90)) + forearm()


def lip(r, z):
    from manifold3d import CrossSection, Manifold

    profile = CrossSection.circle(1.3, quality=24).translate((r, z))
    return Manifold.revolve(profile, quality=180)


def select():
    choices = [Drive(r) for r in P.radii]
    return next(
        d for d in choices if min(d.margins()[:2]) >= P.clearance and d.margins()[2] > 0
    )
