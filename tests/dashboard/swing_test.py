"""Keep the strongest replay across batches and model changes."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from robot.control import swing
from robot.dashboard import hardware, motor_schema
from robot.dashboard.swing import Planner
from robot.dashboard.swing_plans import Plans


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
            progress(1, swing.REFERENCE)
            self.assertEqual(planner.latest["seed"], seed)
            return swing.REFERENCE * (seed / 10)

        def evaluate(plans, plan):
            lost, wins = {1: (4, 1), 2: (4, 2), 3: (5, 50), 4: (4, 2)}.get(
                plan.seed, (6, 0)
            )
            return None, {"Matched": {"lost": lost, "wins": wins}}, [plan.seed]

        with (
            patch.object(swing, "search", search),
            patch.object(Plans, "evaluate", evaluate),
        ):
            planner = Planner()
            first = planner.run({"optimize": True})
            self.assertEqual(first["seed"], 2)
            self.assertTrue(first["improved"])
            self.assertNotEqual(first["board"]["design"], first["design"])
            planner = Planner()
            second = planner.run({"optimize": True})
            self.assertEqual(seeds, list(range(1, 9)))
            self.assertFalse(second["improved"])
            self.assertEqual(second["design"], first["design"])
            self.assertEqual(Planner().run({"optimize": False})["frames"], [2])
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
