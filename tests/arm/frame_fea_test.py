"""Frame force paths, window ligaments and isolation of trial cut files."""

import math
import unittest
from itertools import combinations

import numpy as np
from shapely import Point, Polygon

from robot.arm import balance, hubs, spec, stops
from robot.arm.fea import frame, frame_loads, frame_study, geometry, relief
from robot.arm.sheet import dxf


class FrameTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = spec.load()
        cls.side, cls.carrier, cls.deck, cls.web = relief.sheets(cls.arm)

    def test_web_plot_numeric_load_cases(self):
        cases = {
            name: {"return_mm": [0, 0, -value]}
            for value, name in enumerate(("low", "high", "raised", "folded"), 1)
        }
        row = {"cases": cases, "joined": {"cases": cases}}
        plot = frame_study.web_plot(
            {"selected": "trial", "refined": {"current": row, "trial": row}}
        )
        self.assertEqual(plot["x"]["values"], [1, 2, 3, 4])
        self.assertEqual(len(plot["series"]), 4)
        for series in plot["series"]:
            self.assertEqual(series["y"], [1, 2, 3, 4])

    def test_shoulder_cases_and_flat(self):
        cases = frame_loads.cases(self.arm, self.side)
        loads = cases[0].loads
        moment = sum(
            self.side.holes[i].at[0] * w[1] - self.side.holes[i].at[1] * w[0]
            for i, w in loads.items()
        )
        self.assertAlmostEqual(moment, frame_loads.peak(self.arm, "shoulder_lift"))
        self.assertEqual(
            sum(w[2] for w in cases[1].loads.values()), self.arm.frame_study.side_force
        )
        original = hubs.turret_flat(self.arm, hubs.layout(self.arm))
        self.assertFalse(list(relief.variants(self.arm, self.carrier)))
        for _, plate in relief.variants(self.arm, self.side):
            blank = relief.blank(self.arm, plate)
            self.assertEqual(blank.holes[: len(original.holes)], original.holes)
            self.assertEqual(blank.bends, original.bends)
            self.assertAlmostEqual(
                original.mass - blank.mass, 2 * (self.side.mass - plate.mass)
            )
            for h in blank.holes[len(original.holes) :]:
                for start, _ in blank.bends:
                    self.assertGreaterEqual(
                        abs(h.at[0] - start[0]) - h.diameter / 2,
                        plate.thickness * self.arm.frame_study.bend_clearance,
                    )
        self.assertEqual(dxf(original), dxf(relief.blank(self.arm, self.side)))

    def test_cut_clearance(self):
        for plate in (self.side, self.deck):
            zone = relief.zone(self.arm, plate)
            for _, variant in relief.variants(self.arm, plate):
                cuts = variant.holes[len(plate.holes) :]
                for cut in cuts:
                    self.assertTrue(
                        zone.covers(
                            Point(cut.at).buffer(cut.diameter / 2, quad_segs=128)
                        )
                    )
                for a, b in combinations(cuts, 2):
                    self.assertGreaterEqual(
                        math.dist(a.at, b.at) - (a.diameter + b.diameter) / 2,
                        relief.clearance(self.arm, plate),
                    )

    def test_web_windows(self):
        gap = relief.clearance(self.arm, self.web)
        layouts = dict(relief.variants(self.arm, self.web))
        self.assertTrue(layouts)
        penalty = {k: 1.5 if k.endswith("100") else 0.8 for k in layouts}
        layouts.update(relief.feedback(self.web, layouts, penalty))
        for p in layouts.values():
            self.assertLess(p.mass, self.web.mass)
            self.assertEqual(p.holes, self.web.holes)
            for w in p.windows:
                q = relief.core(w)
                self.assertGreaterEqual(
                    q.distance(Polygon(p.outline).boundary) - w.corners, gap
                )
                for h in p.holes:
                    self.assertGreaterEqual(
                        q.distance(Point(h.at)) - w.corners - h.diameter / 2, gap
                    )
            for a, b in combinations(p.windows, 2):
                self.assertGreaterEqual(
                    relief.core(a).distance(relief.core(b)) - a.corners - b.corners, gap
                )
        self.assertAlmostEqual(
            geometry.solid(p).mass, p.area * p.thickness * 1e9, places=4
        )

    def test_sheave_and_deck_balance(self):
        # Internal spring and inter-pulley cable forces cancel. Only the line
        # toward the arm and the modeled dead weights remain on the deck.
        for s in balance.slides(self.arm):
            ties, pull = frame_loads.route(s, 0, s.height)
            fx, fz = ties.sum(axis=0)
            self.assertAlmostEqual(fx, pull.tension * math.sin(pull.tangent))
            self.assertAlmostEqual(
                fz + pull.tension - pull.thrust,
                -pull.tension * math.cos(pull.tangent) - s.frame.carriage_mass * 9.81,
            )
        deck = {c.name: c for c in frame_loads.cases(self.arm, self.deck)}
        for name, routes in frame_loads.poses(self.arm):
            force = np.sum(list(deck[name].loads.values()), axis=0)
            self.assertAlmostEqual(force[0], sum(x[:, 0].sum() for x, _ in routes))
            weight = sum(
                (s.frame.carriage_mass + s.drive.motor_mass + s.drive.guide_mass) * 9.81
                for s in balance.slides(self.arm)
            )
            self.assertAlmostEqual(
                force[2],
                -weight - sum(p.tension * math.cos(p.tangent) for _, p in routes),
            )

    def test_web_support_and_stop(self):
        half = frame_loads.cases(self.arm, self.web)
        joined = frame_loads.cases(self.arm, self.web, joined=True)
        for a, b in zip(half, joined, strict=True):
            np.testing.assert_allclose(
                np.array(list(a.loads.values())) * 2, list(b.loads.values())
            )
        rows = frame.solve(self.arm, self.web, 11, "reference")["cases"]
        pad = stops.cushions(self.arm)[1]
        self.assertAlmostEqual(
            rows["upper_stop"]["moment_Nmm"][2] - rows["raised"]["moment_Nmm"][2],
            pad.radius * pad.stiffness * pad.stroke * 500,
        )
        self.assertGreater(
            rows["high"]["max_vertex_mm"], rows["centred"]["max_vertex_mm"]
        )
