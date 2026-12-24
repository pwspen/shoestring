"""Geometric screens. End positions are imposed, independent of stiffness."""

from dataclasses import replace
from itertools import product
from math import ceil, degrees, radians

import numpy as np

from robot.arm.paddle import geometry as g
from robot.arm.paddle.model import Pose


def gap(left, right, bound):
    """Distance up to bound. Skip separated boxes before the mesh query."""
    for a, b in product(left, right):
        x, y, z, u, v, w = a.bounding_box()
        i, j, k, l, m, n = b.bounding_box()
        if max(i - u, j - v, k - w, x - l, y - m, z - n) < bound:
            bound = min(bound, a.min_gap(b, bound))
    return bound


def path(a, b):
    delta = np.array([b.opening - a.opening, b.bend - a.bend, b.spread - a.spread])
    for t in np.linspace(0, 1, 1 + ceil(degrees(max(abs(delta))))):
        yield Pose(*(np.array([a.opening, a.bend, a.spread]) + t * delta))


class Screen:
    def __init__(self, s):
        self.s = s
        self.fixed = [g.frame(s), g.palm(s)]
        self.pivots = [g.pivot(s, pair) for pair in (False, True)]
        self.bulb = g.shoulder(s)
        self.caps = [g.pad(s, pair) for pair in (False, True)]

    def branch(self, q, lane):
        return list(g.digit(self.s, q, lane, self.bulb, self.caps[bool(lane)]))

    def clearances(self, q):
        """Symmetry permits one branch. Include both moving saddles and axles."""
        s = self.s
        thumb, pair = self.branch(q, 0), self.branch(q, 1)
        ends = [[self.pivots[i], g.heel(s, q, i), g.axle(s, i)] for i in (0, 1)]
        return np.array(
            [
                gap(thumb, pair, s.first),
                min(gap(thumb, ends[1], s.first), gap(pair, ends[0], s.first)),
                gap(thumb + pair, self.fixed, s.first),
            ]
        )

    def sweep(self, spread):
        s = self.s
        start = Pose(0, s.pinch, spread)
        end = replace(s.fist, spread=spread)
        return np.min([self.clearances(q) for q in path(start, end)], axis=0)

    def approach(self):
        s = self.s
        poses = s.poses()
        result = []
        for a, b in (("open", "pinch"), ("pinch", "spread"), ("open", "wrap")):
            for q in path(poses[a], poses[b]):
                gaps = self.clearances(q)
                # Tangency at the seam is intentional. Check for finite penetration.
                if gaps[0] < 1e-8:
                    for t, u in product(self.branch(q, 0), self.branch(q, 1)):
                        if (t ^ u).volume() > 1e-12:
                            raise ValueError(
                                f"unintended overlap during {a} to {b} at {q}"
                            )
                result.append(gaps[1:])
        return np.min(result, axis=0)

    def blocked(self, spread, *, routed=True):
        """One branch held, its mate driven further. Stop at thumb contact."""
        s = self.s
        q = replace(s.poses()["blocked"], spread=spread)
        if not routed:
            q = replace(q, other=min(s.limit, s.pinch + radians(s.p.blocked)))
        start = s.tip(replace(q, other=None), -1)
        obstacles = (
            self.branch(q, 0) + self.fixed + [self.pivots[0], g.heel(s, q, False)]
        )
        last = s.pinch
        for b in np.linspace(s.pinch, q.other, ceil(degrees(q.other - s.pinch)) + 1)[
            1:
        ]:
            if gap(self.branch(replace(q, other=b), -1), obstacles, s.first) < 1e-8:
                break
            last = b
        end = s.tip(replace(q, other=last), -1)
        return last - s.pinch, np.linalg.norm(end - start)

    def inlets(self):
        """Sweep the full straight disconnect envelopes up to the socket faces."""
        from robot.arm.bank.detail import strand
        from robot.arm.paddle.drive import leads

        s = self.s
        t = s.arm.tripod
        # The straight tails are stationary up to the axle tangent.
        bodies = self.fixed + [g.heel(s, Pose(0, 0), i) for i in (0, 1)]
        for i, (face, contact, direction) in enumerate(leads(s)):
            length = s.f.link_open[i] + t.link_length / 2
            if np.linalg.norm(contact - face) < length + t.clearance:
                raise ValueError("disconnect passes the transfer point")
            line = strand([face, contact], s.arm.tendon.line / 2)
            link = strand([face, face + length * direction], t.link_od / 2)
            yield gap([line, link], bodies, s.first)

    def stopped(self):
        """Ideal free curl to the root stop, then finish bending the webs."""
        from robot.arm.paddle.drive import free_bend

        s = self.s
        a = Pose(0, free_bend(s, 0), s.spread)
        b = replace(s.fist, bend=free_bend(s, s.fist.opening))
        return np.min(
            [self.clearances(q) for q in (*path(a, b), *path(b, s.fist))], axis=0
        )
