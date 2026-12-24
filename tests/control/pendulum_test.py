"""Offline balance and calibration checks. No hardware."""

import json
import sqlite3
import tempfile
import tomllib
import unittest
from pathlib import Path

import numpy as np

from robot.control import pendulum as p


class PendulumTest(unittest.TestCase):
    def setUp(self):
        self.cfg = tomllib.loads(p.CONFIG.read_text())
        self.full = self.cfg["tube"]["length_mm"] / 1000
        self.geometry = p.mechanics(self.cfg, self.full, self.full, 0)

    def test_assembled_design_matches_firmware(self):
        from robot.control import balance_design as design

        raw = p.CONFIG.read_bytes()
        self.assertEqual(design.source(raw), design.OUTPUT.read_text())
        _, params = design.assembly(raw)
        self.assertAlmostEqual(params[0], 0.03659898, places=7)

    def test_assembly_supports_unequal_tubes_and_tip_load(self):
        from robot.control import balance_design as design

        raw = p.CONFIG.read_bytes()
        _, original = design.assembly(raw)
        _, changed = design.assembly(
            raw.replace(b"[assembly]", b"[assembly]\nlower_mass_g = 140\ntip_g = 25")
        )
        lower, upper = 0.3922, 0.4442
        self.assertAlmostEqual(changed[1] - original[1], 0.025 * lower * upper)
        self.assertAlmostEqual(changed[2] - original[2], 0.025 * upper**2)
        self.assertGreater(changed[0] - original[0], 0.025 * lower**2)
        self.assertNotEqual(
            design.source(raw.replace(b"[assembly]", b"[assembly]\ntip_g = 25")).split(
                "COUPLING:"
            )[1],
            design.source(raw).split("COUPLING:")[1],
        )

    def test_full_tubes_and_partial_overhang(self):
        a, b, d, g, h = self.geometry
        length = self.full
        mass = self.cfg["tube"]["mass_g"] / 1000
        self.assertAlmostEqual(b, mass * length**2 / 2)
        self.assertAlmostEqual(h, mass * length * self.cfg["simulation"]["gravity"] / 2)
        self.assertGreater(a * d - b * b, 0)
        self.assertGreater(g, h)
        # Move the pivot to the center of an intact upper tube.
        centered = p.mechanics(self.cfg, length, length / 2, 0)
        self.assertEqual(centered[1], 0)
        self.assertEqual(centered[4], 0)
        self.assertAlmostEqual(centered[2], d - mass * (length / 2) ** 2)
        self.assertEqual(centered[0], a)

    def test_linearized_feedback_and_motor_only_observability(self):
        k, f, u, _ = p.design(self.cfg, self.geometry)
        self.assertGreater(max(abs(np.linalg.eigvals(f))), 1)
        self.assertLess(max(abs(np.linalg.eigvals(f - np.outer(u, k)))), 1)
        obs = np.array([np.linalg.matrix_power(f, i)[0] for i in [0, 20, 40, 60]])
        self.assertEqual(np.linalg.matrix_rank(obs), 4)

    def test_repeatable_and_failure_is_sticky(self):
        self.cfg["simulation"].update(duration_ms=60, settle_ms=20, trials=5)
        args = self.cfg, np.array([self.geometry]), self.cfg["conditions"][0]
        for second, fuse in [(False, False), (True, False), (False, True)]:
            result = p.simulate(*args, second, fuse=fuse)
            self.assertEqual(result, p.simulate(*args, second, fuse=fuse))
        self.cfg["simulation"]["fall_deg"] = 0
        result = p.simulate(*args, False)[0]
        self.assertEqual((result["wins"], result["lost"], result["rmse"]), (0, 5, None))

    def test_snapshot_matches_config_and_counts(self):
        data = json.loads(p.OUTPUT.read_text())
        self.assertEqual(data["config"], self.cfg)
        t = self.cfg["tube"]
        cells = len(t["lower_mm"]) * len(t["upper_mm"]) * len(t["tip_g"])
        self.assertEqual(len(data["results"]), 3 * len(self.cfg["conditions"]))
        self.assertEqual(len(data["validation"]), len(data["results"]))
        for grid in data["results"]:
            self.assertEqual(len(grid), cells)
            for cell in grid:
                self.assertLessEqual(
                    cell["wins"] + cell["lost"], self.cfg["simulation"]["trials"]
                )

    def test_calibration_separates_windows_and_skips_gaps(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "test.db"
            db = sqlite3.connect(path)
            db.executescript(
                "CREATE TABLE runs(id); INSERT INTO runs VALUES(1); CREATE TABLE samples(id,seq,report);"
            )
            for i, count in enumerate([500, 100, 101, 100, 100, 200, 300]):
                report = {
                    "state": "drive",
                    "fault": "OK",
                    "tick": 0 if not i else 1000 + 400 * i,
                    "rotor": count,
                    "q": 100 * i + i % 3,
                    "target": 100 * i,
                }
                db.execute("INSERT INTO samples VALUES(1,?,?)", (i, json.dumps(report)))
            db.commit()
            db.close()
            result = p.measure(path, {**self.cfg["history"], "window": 3})
            self.assertEqual(
                (result["quiet"], result["moving"], result["period_ms"]), (1, 1, 20)
            )
            self.assertEqual(result["rotor_counts"], 0.577)
            self.assertEqual(result["moving_ma"], 1)
