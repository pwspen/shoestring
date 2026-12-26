"""Open tangent seats. Local X points out, +Y points toward the loaded cord."""

from dataclasses import dataclass
from math import degrees, hypot, pi

from manifold3d import CrossSection, Manifold

from .layout import P, box, pin
from .links import along

KNOT = 3.5
SADDLE = 4
CROWN = 2.8
BACKING = 12
RUN = 9


@dataclass(frozen=True)
class Anchor:
    radius: float
    side: int
    start: float
    height: float

    @property
    def seat(self):
        return hypot(self.radius, KNOT), -self.side * pi / 2

    def place(self, body):
        if self.side < 0:
            body = body.rotate((180, 0, 0))
        return body.rotate((0, 0, degrees(self.start)))

    def land(self):
        # Blend a thickened rim into the web and raise the bearing face
        # on the loaded lane only. Leave the crossing lane at its normal OD.
        r = self.radius
        pad = pin(r - BACKING / 2, 0, P.rim_low, BACKING / 2, P.rim_width)
        cheek = pin(r - 5, 0, 0, 5 + CROWN, P.rim_high)
        # Keep the full bearing section behind the slot before rounding
        # back into the rim. The second end is on the loaded side.
        angle = degrees(RUN / r)
        profile = CrossSection.square((BACKING + CROWN, P.rim_high)).translate(
            (r - BACKING, 0)
        )
        rib = Manifold.revolve(profile, quality=360, revolve_degrees=angle)
        return self.place(pad + cheek + rib + cheek.rotate((0, 0, angle)))

    def tool(self):
        r, z = self.radius, abs(self.height)
        # Remove the outer half of the seat, including the tail exit.
        seat = pin(0, 0, 0, SADDLE, 12).rotate((90, 0, 0)).translate((r, 0, z))
        trim = box(r + 4, -6, 0, 8, 12, P.rim_high + 1)
        return self.place(seat + trim)

    def knot(self):
        return self.place(
            Manifold.sphere(KNOT, quality=48).translate(
                (self.radius, -KNOT, abs(self.height))
            )
        )

    def insertion(self):
        return (
            self.place(
                along(self.radius, abs(self.height), KNOT, 26).translate((0, -KNOT, 0))
            )
            + self.knot()
        )
