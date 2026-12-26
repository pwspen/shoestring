"""Quarter-circle fairlead from the running groove to an inward stopper."""

from dataclasses import dataclass
from math import atan2, hypot, pi

import numpy as np
from manifold3d import CrossSection, Manifold

from .anchor import KNOT, Anchor
from .layout import P, pin
from .links import along


@dataclass(frozen=True)
class Eye(Anchor):
    straight: float = 2.0

    @staticmethod
    def offset(radius, straight):
        return atan2(P.rotor_bend, radius - P.rotor_bend - straight - KNOT)

    @property
    def face(self):
        return self.radius - P.rotor_bend - self.straight

    @property
    def seat(self):
        return hypot(self.face - KNOT, P.rotor_bend), -self.side * pi / 2

    def local(self, x, y):
        c, s = np.cos(self.start), np.sin(self.start)
        x, y = np.broadcast_arrays(x, self.side * y)
        return np.stack(
            [x * c - y * s, x * s + y * c, np.full_like(x, self.height)], axis=-1
        )

    def bend(self, angle):
        return self.local(
            self.radius - P.rotor_bend * (1 - np.cos(angle)),
            -P.rotor_bend * np.sin(angle),
        )

    def elbow(self, radius):
        # Revolve in local XY, then reflect to follow the incoming tangent.
        b = P.rotor_bend
        section = CrossSection.circle(radius, quality=48).translate((b, 0))
        return (
            Manifold.revolve(section, quality=192, revolve_degrees=90)
            .mirror((0, 1, 0))
            .translate((self.radius - b, 0, abs(self.height)))
        )

    def tube(self, radius, extra=0):
        return (
            pin(0, 0, 0, radius, self.straight + extra, quality=48)
            .rotate((0, 90, 0))
            .translate((self.face - extra, -P.rotor_bend, abs(self.height)))
        )

    def land(self):
        radius = P.rim_high - abs(self.height) - 0.05
        return self.place(self.elbow(radius) + self.tube(radius))

    def tool(self):
        radius = P.rotor_eye / 2
        # Overlap the open groove to avoid coincident end caps at tangency.
        lead = (
            pin(0, 0, 0, radius, 0.45, quality=48)
            .rotate((-90, 0, 0))
            .translate((self.radius, 0, abs(self.height)))
        )
        return self.place(self.elbow(radius) + self.tube(radius, 1) + lead)

    def knot(self):
        return self.place(
            Manifold.sphere(KNOT, quality=48).translate(
                (self.face - KNOT, -P.rotor_bend, abs(self.height))
            )
        )

    def insertion(self):
        """Axial knot draw envelope. Only used for collision tests."""
        knot = self.knot()
        return Manifold.batch_hull([knot, knot.translate((0, 0, self.side * 28))])

    def outlet(self):
        # Keep the full seat and the start of the tail clear of the
        # existing web. No cut is made with this gauge.
        return self.place(
            along(self.face - 1, abs(self.height), 3.2, 1.5).translate(
                (0, -P.rotor_bend, 0)
            )
        )

    def loads(self, tension):
        # Integrate T dt along the bend. The straight eye reacts the knot.
        a = np.linspace(0, pi / 2, 33)
        tangent = self.local(-np.sin(a), -np.cos(a))
        tangent[:, 2] = 0
        points = self.bend((a[:-1] + a[1:]) / 2)
        seat = self.local(self.face, -P.rotor_bend)
        return np.vstack((points, seat)), tension * np.vstack(
            (np.diff(tangent, axis=0), -tangent[-1])
        )
