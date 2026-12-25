"""Keep the strongest replay across batches and model changes."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from robot.control import balance_design, swing
from robot.dashboard import hardware, motor_schema
from robot.dashboard.swing import Planner, durations, rank
from robot.dashboard.swing_plans import Plan, Plans


class SwingTest(unittest.TestCase):
    def setUp(self):
        folder = self.enterContext(tempfile.TemporaryDirectory())
        self.enterContext(
            patch.object(hardware, "CONFIG", Path(folder) / "hardware.json")
        )
        self.raw = motor_schema.BALANCE_PATH.read_bytes()
        self.rig = motor_schema.load()["hardware"]

    def test_retain_winner_after_restart_and_worse_batch(self):
        seeds = []

        def search(cfg, progress, *, seed):
            seeds.append(seed)
            knots = np.zeros(1 + swing.catch_time(cfg) // swing.INTERVAL)
            knots[1] = seed / 10
            progress(1, knots)
            self.assertEqual(planner.latest["seed"], seed)
            self.assertEqual(planner.latest["catch"], swing.catch_time(cfg))
            return knots

        checks = []

        def evaluate(plans, plan, *, check_batch=None):
            lost, wins = {1: (4, 1), 2: (4, 2), 3: (5, 50), 4: (4, 2)}.get(
                plan.seed, (6, 0)
            )
            results = {
                "Matched": {"lost": 0, "wins": 1},
                "Search": {"lost": lost, "wins": wins},
            }
            if check_batch is not None:
                checks.append((plan.seed, check_batch))
                results["Independent"] = {"lost": 8192, "wins": 0}
            return None, results, [plan.seed]

        with (
            patch.object(swing, "search", search),
            patch.object(Plans, "evaluate", evaluate),
        ):
            planner = Planner()
            first = planner.run({"optimize": True})
            self.assertEqual(first["seed"], 3)
            self.assertEqual(first["catch"], 3400)
            self.assertEqual(first["duration"], 3400 + swing.BALANCE_MS)
            self.assertEqual(
                [item["catch"] for item in first["attempts"]],
                [2200, 1800, 2200, 3400, 5000],
            )
            self.assertTrue(first["improved"])
            self.assertNotEqual(first["board"]["design"], first["design"])
            planner = Planner()
            second = planner.run({"optimize": True})
            self.assertEqual(seeds, list(range(1, 9)))
            self.assertFalse(second["improved"])
            self.assertEqual(second["design"], first["design"])
            self.assertEqual(Planner().run({"optimize": False})["frames"], [3])
        self.assertEqual(checks, [(3, 5), (3, 9), (3, 9)])
        self.assertEqual(Plans(self.raw, self.rig).seeds(), [9, 10, 11, 12])
        changed = self.rig | {"values": self.rig["values"] | {"lower_mm": 300}}
        for plans in (Plans(self.raw, changed), Plans(self.raw + b"\n", self.rig)):
            self.assertIsNone(plans.best.seed)
            self.assertEqual(plans.seeds(), [1, 2, 3, 4])

    def test_retry_after_objective_change_keeps_installed_sequence(self):
        plans = Plans(self.raw, self.rig)
        hardware.write_settings(
            plans.path,
            {
                "next_seed": 9,
                "winners": [{"seed": 7, "knots": swing.REFERENCE.tolist()}],
            },
        )
        migrated = Plans(self.raw, self.rig)
        self.assertEqual(migrated.seeds(), [1, 2, 3, 4])
        self.assertEqual(migrated.best.seed, 7)
        installed = migrated.design(migrated.best)
        migrated.save(migrated.best)
        reloaded = Plans(self.raw, self.rig)
        self.assertEqual(reloaded.seeds(), [5, 6, 7, 8])
        self.assertEqual(reloaded.find(installed), migrated.best)

    def test_adaptive_upgrade_keeps_knots_and_rescores_older_winner(self):
        plans = Plans(self.raw, self.rig)
        early = Plan(1, tuple(swing.REFERENCE.tolist()), swing.BALANCE_MS)
        old = balance_design.identity(
            self.raw, plans.values, early.knots, early.balance_ms, legacy=True
        )
        hardware.write_settings(
            plans.path,
            {
                "search_version": 3,
                "next_seed": 9,
                "winners": [
                    {
                        "seed": i,
                        "knots": (swing.REFERENCE / i).tolist(),
                        "balance_ms": swing.BALANCE_MS,
                    }
                    for i in (1, 2)
                ],
            },
        )
        migrated = Plans(self.raw, self.rig)
        self.assertEqual(migrated.best.seed, 2)
        self.assertIsNone(migrated.find(old))
        self.assertEqual(migrated.find(old, legacy=True), early)
        self.assertEqual(migrated.seeds()[0], 9)

        def evaluate(plans, plan, **kwargs):
            return None, {"Search": {"lost": 0, "wins": int(plan.seed == 1)}}, []

        with (
            patch.object(Plans, "evaluate", evaluate),
            patch.object(swing, "search", return_value=swing.REFERENCE),
        ):
            result = Planner().run({"optimize": True})
        self.assertEqual(result["design"], migrated.design(early))
        self.assertFalse(Plans(self.raw, self.rig).rescore)

    def test_settling_then_survival_then_time(self):
        short = Plan(1, (0.0,) * 17, swing.BALANCE_MS)
        long = Plan(2, (0.0,) * 51, swing.BALANCE_MS)

        def score(plan, wins, lost):
            return rank({"Search": {"wins": wins, "lost": lost}}, plan)

        self.assertGreater(score(long, 3, 100), score(short, 2, 0))
        self.assertGreater(score(long, 3, 0), score(short, 3, 1))
        self.assertGreater(score(short, 3, 0), score(long, 3, 0))
        self.assertNotEqual(durations(1), durations(2))
        for batch in range(30):
            times = durations(batch)
            self.assertEqual(len(set(times)), 4)
            self.assertTrue(
                all(0 < t <= 5000 and t % swing.INTERVAL == 0 for t in times)
            )

    def test_only_shared_sample_controls_selection(self):
        plan = Plan()
        results = {"Search": {"wins": 4, "lost": 1500}}
        checked = results | {
            "Independent": {"wins": 8000, "lost": 0},
            "Matched": {"lost": 0, "wins": 1},
        }
        self.assertEqual(rank(checked, plan), rank(results, plan))
        self.assertGreater(
            rank({"Search": {"wins": 5, "lost": 1500}}, plan), rank(checked, plan)
        )
