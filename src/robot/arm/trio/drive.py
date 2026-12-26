"""One continuous line. Angles measured in the upper-link frame."""

from dataclasses import dataclass, replace
from math import acos, atan, pi, tau

import numpy as np

from robot.arm.bench_drive import GROOVE, groove_tool

from .anchor import CROWN, KNOT, Anchor
from .eye import Eye
from .layout import AXLE, LEAD, LINE, TRAVEL, TUBE, ZERO, D, P, mount, pin
from .links import forearm
from .traction import REFERENCE, limit


@dataclass(frozen=True)
class Drive:
    r: float
    whole: int = 2
    standoff: float = 0
    outlet_length: float = 2
    span: float = D

    @property
    def cord(self):
        return P.rotor_cord if self.standoff else LINE

    @property
    def lead(self):
        return P.rotor_lead if self.standoff else LEAD

    @property
    def groove(self):
        return P.rotor_groove if self.standoff else GROOVE

    @property
    def angle(self):
        return acos(-self.r / self.span)

    @property
    def half(self):
        return self.whole / 2 + (pi - self.angle) / tau

    @property
    def neutral_wrap(self):
        if self.standoff:
            return (
                self.angle + pi / 2 - Eye.offset(2 * self.r, self.outlet_length)
            ) / tau
        # The stopper center lies one knot radius past the tangent plane.
        return (self.angle + pi / 2 - atan(KNOT / (2 * self.r))) / tau

    @property
    def fore_offset(self):
        return 2 * self.r + P.groove_wall + TUBE + self.standoff

    def path(self, side, wheel, t):
        """From neutral tangency towards pinion midpoint or drum throat."""
        direction = side if wheel == 1 else -side
        start = side * self.half * self.lead
        if wheel == 2:
            # After the last moving tangent, ease the helix into a planar
            # groove. The final arc and the knot share the same axial height.
            blend = 0.05
            u = np.clip(t - TRAVEL, 0, blend)
            travel = np.minimum(t, TRAVEL) + u - u**2 / (2 * blend)
        else:
            travel = t
        return (
            side * self.angle + direction * tau * t,
            start - direction * self.lead * wheel * travel,
        )

    def edge(self, side, wheel, q):
        # q in output turns about mid-stroke. The pinion turns twice as far.
        return self.path(side, wheel, side * q * (-2 if wheel == 1 else 1))

    def margins(self):
        rows = []
        for q in np.linspace(-TRAVEL, TRAVEL, 271):
            for side in (-1, 1):
                a, z = self.edge(side, 1, q)
                b, w = self.edge(side, 2, q)
                assert abs(a + 2 * tau * q - side * self.angle) < 1e-10
                assert abs(b + tau * q - side * self.angle) < 1e-10
                assert abs(w - z) < 1e-10
                rows.append(
                    (
                        min(z - P.pinion_back, P.drive_face - z) - self.cord / 2,
                        min(w - P.rim_low, P.rim_high - w) - self.cord / 2,
                        360 * (self.neutral_wrap + side * q),
                    )
                )
        return np.min(rows, axis=0)

    def runout(self, wheel):
        # Continue until even the inside of the departing rope clears the
        # land, then allow 2 mm more tangent length for the cutter end.
        r = wheel * self.r
        return (acos((r - self.cord / 2) / (r + P.groove_wall)) + 2 / r) / tau

    def flare(self, wheel):
        if self.standoff:
            return 0.065 if wheel == 1 else 0.16
        # Pinion ridges must also separate neighboring turns.
        return 0.05 if wheel == 1 else 0.12

    def exit_gap(self, wheel):
        """Sample axial clearance of a round tangent strand in a flared helix.

        A change in fold just rotates and translates the local section.
        At radius r+u the angular offset sets both the distance from the
        tangent plane and the axial shift of the groove center.
        """
        r = self.r * wheel
        radius = self.cord / 2
        u = np.linspace(-radius, P.groove_wall, 501)[:, None]
        angle = np.linspace(0, tau * self.runout(wheel), 601)
        radial = (r + u) * np.cos(angle) - r
        cord = np.sqrt(np.maximum(0, radius**2 - radial**2))
        shift = wheel * self.lead * angle / tau
        width = np.sqrt(self.groove**2 - np.minimum(0, u) ** 2)
        width += self.flare(wheel) * np.maximum(0, u)
        return float(np.min((width - cord - shift)[np.abs(radial) <= radius]))

    def pinion(self):
        depth = P.drive_face - P.pinion_back
        body = mount(pin(0, 0, 0, self.r, depth, quality=360), depth)
        body = body.rotate((0, 180, 0)).translate((0, 0, P.drive_face))
        body += pin(
            0, 0, P.pinion_back, self.r + P.groove_wall, -2 * P.pinion_back, quality=360
        ) - pin(0, 0, P.pinion_back - 1, self.r - 1, 2 - 2 * P.pinion_back)
        reach = 2 * TRAVEL + self.runout(1)
        a, z = self.path(1, 1, np.linspace(-reach, 2 * self.half + reach, 901)[:, None])
        return body - groove_tool(
            self.r, a, z, wall=P.groove_wall, flare=self.flare(1), groove=self.groove
        )

    def anchor(self, side):
        args = (2 * self.r, side, *self.path(side, 2, self.neutral_wrap))
        return Eye(*args, self.outlet_length) if self.standoff else Anchor(*args)

    def tracks(self, side):
        a, z = self.path(
            side,
            2,
            np.linspace(-TRAVEL - self.runout(2), self.neutral_wrap, 361)[:, None],
        )
        return groove_tool(
            2 * self.r, a, z, wall=CROWN, flare=self.flare(2), groove=self.groove
        )

    def fit_outlets(self, blank, row):
        """Find a common length and rephase to keep the knots opposite."""

        def exposed(eye):
            for tool in (eye.outlet(), eye.insertion()):
                gauge = tool.rotate((0, 0, -ZERO))
                if blank.min_gap(gauge, 0.5) < 0.35 or (blank ^ gauge).volume() >= 1e-5:
                    return False
            return True

        for length in np.arange(2.0, 2 * self.r - P.rotor_bend - AXLE.seat - 10, 0.5):
            drive = replace(self, outlet_length=float(length))
            if all(exposed(drive.anchor(side)) for side in (-1, 1)):
                row["outlet_length"] = float(length)
                return drive.finish_wheel(blank)
        raise ValueError("No exposed pair of knot seats before the hub")

    def finish_wheel(self, blank):
        # The two sleeves overlap the inner rim. Only the running grooves
        # and actual cord lumens remove material, never a mirrored cutter.
        body = blank
        for side in (-1, 1):
            eye = self.anchor(side)
            sleeve = eye.land() ^ pin(0, 0, -11, 2 * self.r - 3, 22)
            body += sleeve.rotate((0, 0, -ZERO))
            body -= self.tracks(side).rotate((0, 0, -ZERO))
            body -= eye.tool().rotate((0, 0, -ZERO))
        return body.simplify(0.005)

    def wheel(self, *, interfaces=False, blank=False):
        r = 2 * self.r
        lo, hi = P.rim_low, P.rim_high
        h = hi - lo
        body = pin(0, 0, lo, r + P.groove_wall, h, quality=360)
        if interfaces:
            body -= pin(0, 0, lo - 1, r - 5, h + 2)
        else:
            for start in (lo - 1, 3.5):
                body -= pin(0, 0, start, r - 5, hi - 2.5)
        body += pin(0, 0, lo, 14.5, h)
        body -= pin(0, 0, lo - 1, 8, h + 2)
        if not blank:
            for side in (-1, 1):
                land = self.anchor(side).land()
                if self.standoff:
                    land ^= pin(0, 0, lo, r + P.groove_wall, h, quality=360)
                body += land
        for side in (-1, 1):
            body -= pin(
                0,
                0,
                hi - AXLE.width if side > 0 else lo - 1,
                AXLE.seat,
                AXLE.width + 1,
            )
            if blank:
                continue
            body -= self.tracks(side)
            body -= self.anchor(side).tool()

        body = body.rotate((0, 0, -ZERO))
        return body.simplify(0.005) if self.standoff and not blank else body

    def drum(self, windows=()):
        from .topology import rolled_cut

        body = self.wheel()
        for outline in windows:
            body -= rolled_cut(outline, 3.5, P.web_edge)
        return body + forearm(self)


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
