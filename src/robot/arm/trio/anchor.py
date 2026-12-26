"""Rim-loaded stoppers. Coordinates before the drum's quarter-turn in CAD."""

from dataclasses import dataclass
from math import degrees, radians

import numpy as np
from manifold3d import CrossSection, Manifold

from .layout import P, pin
from .links import along

BEND = 16
TURN = radians(54)
KNOT = 3.5
POCKET = 4
BORE = 1.5


@dataclass(frozen=True)
class Anchor:
    radius: float
    side: int
    start: float
    height: float

    def path(self, t):
        """Polar coordinates of the inward arc tangent to the pitch circle."""
        x = self.radius - BEND + BEND * np.cos(t)
        y = -self.side * BEND * np.sin(t)
        return np.hypot(x, y), self.start + np.arctan2(y, x)

    @property
    def seat(self):
        return self.path(TURN)

    def place(self, body):
        return body.rotate((0, 0, degrees(self.seat[1])))

    def land(self):
        r, _ = self.seat
        return self.place(pin(r - 3, 0, P.rim_low, 8, P.rim_width))

    def tool(self):
        # Overlap the open groove slightly so there is no membrane at entry.
        section = CrossSection.circle(BORE, quality=40).translate((BEND, self.height))
        # Open the first 24 degrees to the rim for leading the line.
        # A short closed bridge retains it before it reaches the pocket.
        mouth = CrossSection.square((5, 2 * BORE)).translate((BEND, self.height - BORE))
        bore = Manifold.revolve(
            section, quality=240, revolve_degrees=-self.side * (degrees(TURN) + 6)
        )
        bore += Manifold.revolve(mouth, quality=240, revolve_degrees=-self.side * 30)
        bore = bore.rotate((0, 0, self.side * 6)).translate((self.radius - BEND, 0, 0))
        bore = bore.rotate((0, 0, degrees(self.start)))
        r, _ = self.seat
        pocket = along(r - 4.5, self.height, POCKET, 18)
        return bore + self.place(pocket)

    def knot(self):
        return self.place(
            Manifold.sphere(KNOT, quality=48).translate((self.seat[0], 0, self.height))
        )

    def insertion(self):
        return self.place(along(self.seat[0], self.height, KNOT, 26)) + self.knot()
