"""Solid bench parts shared by section, assembly and interference checks."""

from math import degrees, pi, tau

import numpy as np
from manifold3d import CrossSection
from manifold3d import Manifold as M

from robot.arm.bank.detail import strand
from robot.arm.finger.mechanics import arc, polar, rotation, spring


def pin(xy, r, lo, hi):
    return M.cylinder(hi - lo, r, quality=64).translate((*xy, lo))


def block(start, end, half, lo, hi):
    return M.cube((end - start, 2 * half, hi - lo)).translate((start, -half, lo))


def slot(a, b, r, lo, hi):
    return (pin(a, r, lo, hi) + pin(b, r, lo, hi)).hull()


def sided(part, side):
    return part if side > 0 else part.mirror((0, 0, 1))


def pose(part, xy, angle):
    return part.rotate((0, 0, degrees(angle))).translate((*xy, 0))


class Fixture:
    def __init__(self, route):
        self.route = route
        arm = route.arm
        self.f = arm.fingers
        self.t = arm.finger_trial
        self.c = arm.tripod.running
        self.h = self.t.lane / 2
        self.inner = self.h + self.f.ear
        self.outer = self.inner + self.t.bay
        self.end = self.outer + self.f.ear
        self.land = route.x + route.r
        self.line = arm.tendon.line / 2

    def coil(self, distal, travel):
        """Axial legs enter radial slots. Fixed pitch span allows winding growth."""
        s = spring(self.route.arm, distal, 2)
        radius = s.diameter(travel) / 2
        angles = np.linspace(0, tau * s.wound(travel), int(s.wound(travel) * 64) + 1)
        inset = s.wire / 2 + self.c
        xy = radius * np.column_stack((np.cos(angles), np.sin(angles)))
        points = np.column_stack(
            (xy, np.linspace(self.outer - inset, self.inner + inset, len(xy)))
        )
        return strand(
            np.vstack(([*xy[0], self.end], points, [*xy[-1], self.h])),
            s.wire / 2,
        )

    def plate(self, distal, parent):
        r, f, t, c = self.route, self.f, self.t, self.c
        s = spring(r.arm, distal, 2)
        sign = -1 if parent else 1
        z = self.outer if parent else self.h
        top = z + f.ear
        reach = (-r.base if parent else r.anchor) if distal else -r.base
        a, b = sorted((0, sign * reach))
        disk = pin((0, 0), t.cheek, z, top)
        rail = block(a, b, f.strut / 2, z, top)
        saddle = (sign * r.x, r.y)
        cheek = disk + rail + pin(saddle, t.post if parent else r.r + self.line, z, top)
        low, high = z - c, top + c
        cheek -= pin((0, 0), f.pin / 2 + c, low, high)
        start = 0 if distal else r.first
        phase = 0 if parent else tau * s.wound(0) - start
        cheek -= slot(
            polar(s.diameter(0) / 2, phase),
            polar(s.diameter(s.stroke) / 2, phase),
            s.wire / 2 + c,
            low,
            high,
        )
        # Parent dowel runs in the child's curved through-slot.
        stop = t.dowel / 2
        if parent:
            cheek -= pin((-t.stop, 0), stop, low, high)
        else:
            finish = r.limit if distal else r.last
            # Offset the end-cap centres so the pin contacts at the limit.
            inset = 2 * np.arcsin(c / (2 * t.stop))
            lo, hi = pi - finish + inset, pi - start - inset
            edge = arc((0, 0), t.stop + stop + c, lo, hi)
            back = arc((0, 0), t.stop - stop - c, hi, lo)
            cut = (
                CrossSection([np.vstack((edge, back))])
                .extrude(high - low)
                .translate((0, 0, low))
            )
            for angle in (lo, hi):
                cut += pin(polar(t.stop, angle), stop + c, low, high)
            cheek -= cut
        return cheek

    def fixed(self, distal):
        r, f, t, c = self.route, self.f, self.t, self.c
        yield (
            "axle",
            pin((0, 0), f.pin / 2, -self.end, self.end + t.cap)
            + pin((0, 0), t.post, -self.end - t.cap, -self.end),
        )
        yield (
            "collar",
            pin((0, 0), t.post, self.end, self.end + t.cap)
            - pin((0, 0), f.pin / 2, self.end - c, self.end + t.cap + c),
        )
        yield (
            "drum",
            pin((0, 0), r.r - self.line, -self.h, self.h)
            - pin((0, 0), f.pin / 2 + c, -self.h - c, self.h + c),
        )
        for side in (-1, 1):
            yield (
                f"spacer {side}",
                sided(
                    pin((0, 0), t.boss, self.inner, self.outer)
                    - pin((0, 0), f.pin / 2 + c, self.inner - c, self.outer + c),
                    side,
                ),
            )
            yield (
                f"stop {side}",
                sided(pin((-t.stop, 0), t.dowel / 2, self.h, self.end), side),
            )
            yield f"fork {side}", sided(self.plate(distal, True), side)
        yield "inlet", self.saddle(True)

    def saddle(self, parent):
        r = self.route
        xy = (-r.x if parent else r.x, r.y)
        z = self.outer if parent else self.h
        body = pin(xy, r.r - self.line, -self.h, self.h) + pin(xy, self.t.post, -z, z)
        if parent:
            # Guard the inlet but leave room for the rotating cheek and feed block.
            guard = pin(xy, r.r + self.line, self.h, self.inner - self.c)
            guard -= pin((0, 0), self.t.cheek + self.c, 0, self.inner)
            guard = guard.trim_by_plane((1, 0, 0), -self.land + self.c)
            body += guard + sided(guard, -1)
        return body

    def moving(self, distal):
        for side in (-1, 1):
            yield f"cheek {side}", sided(self.plate(distal, False), side)
        yield "outlet", self.saddle(False)

    def bridge(self, a, b, height):
        r = self.route

        def bore(x, y, radius):
            return (
                pin((0, 0), radius, x, y).rotate((0, 90, 0)).translate((0, r.height, 0))
            )

        body = block(a, b, self.f.strut / 2, -height, height) - bore(
            a - self.c, b + self.c, self.line + self.c
        )
        return body

    def hinge_sweep(self, distal, angles):
        """One symmetric half plus full-width guides in the parent frame."""
        fixed = {
            name: solid
            for name, solid in self.fixed(distal)
            if not name.endswith(" -1")
        }
        moving = dict(self.moving(distal))
        for q in angles:
            points = self.route.joint(q)
            yield (
                q,
                {
                    **fixed,
                    "cheek": pose(moving["cheek 1"], (0, 0), q),
                    "outlet": pose(moving["outlet"], (0, 0), q),
                    "wire": self.coil(distal, q - angles[0]),
                    "cord": strand(
                        np.column_stack((points, np.zeros(len(points)))), self.line
                    ),
                },
            )

    def parts(self, q, b):
        r, f = self.route, self.f
        yield "base", self.bridge(r.base, -self.land, self.outer)
        yield (
            "tunnel",
            pose(self.bridge(self.land, f.proximal - self.land, self.h), (0, 0), q),
        )
        # Step out from the inner cheeks to the next fork.
        for side in (-1, 1):
            yield (
                f"web {side}",
                pose(
                    sided(
                        block(
                            self.land,
                            f.proximal - self.land,
                            f.strut / 2,
                            self.inner,
                            self.outer,
                        ),
                        side,
                    ),
                    (0, 0),
                    q,
                ),
            )
        tip = rotation(q) @ [f.proximal, 0]
        yield "anchor", pose(self.bridge(self.land, r.anchor, self.h), tip, q + b)
        nose = block(r.anchor, f.distal, self.t.anchor, -self.inner, self.inner)
        hole = (
            pin((0, 0), self.t.anchor / 2, r.anchor - self.c, f.distal + self.c)
            .rotate((0, 90, 0))
            .translate((0, r.height, 0))
        )
        yield "knot pocket", pose(nose - hole, tip, q + b)
        knot = (
            pin((0, 0), self.t.anchor / 2 - self.c, r.anchor, f.distal - self.c)
            .rotate((0, 90, 0))
            .translate((0, r.height, 0))
        )
        yield "knot allowance", pose(knot, tip, q + b)
        for distal, origin, angle, turn in ((False, (0, 0), 0, q), (True, tip, q, b)):
            name = "bend " if distal else "root "
            for key, part in self.fixed(distal):
                yield name + key, pose(part, origin, angle)
            for key, part in self.moving(distal):
                yield name + key, pose(part, origin, angle + turn)
            wire = self.coil(distal, turn - (0 if distal else r.first))
            for side in (-1, 1):
                yield name + f"wire {side}", pose(sided(wire, side), origin, angle)
        path = r.path(q, b)
        yield "cord", strand(np.column_stack((path, np.zeros(len(path)))), self.line)
