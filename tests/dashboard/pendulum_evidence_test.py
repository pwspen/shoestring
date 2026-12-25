"""Cross-recording calibration uses only saved hanging motion."""

import json
import unittest
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from robot.dashboard import (
    hardware,
    learning_settings,
    motor,
    motor_runs,
    motor_schema,
    pendulum_evidence,
    pendulum_fit,
)
from robot.rust_report import Sample
from tests.dashboard.pendulum_fit_test import synthetic
from tests.dashboard.rust_motor_test import IDLE


class EvidenceTest(unittest.TestCase):
    def setUp(self):
        folder = Path(self.enterContext(TemporaryDirectory()))
        self.enterContext(patch.object(hardware, "CONFIG", folder / "hardware.json"))
        self.enterContext(
            patch.object(learning_settings, "CONFIG", folder / "learning.toml")
        )
        self.log = motor_runs.RunLog(folder / "history.db")
        self.addCleanup(self.log.close)
        self.schema = motor_schema.load()
        self.rig = self.schema["hardware"]
        self.spec = self.schema["modes"]["learn"]
        self.idle = Sample.parse(
            IDLE.strip() + f" LEARN2 {self.spec['design']} 0".encode()
        )

    def record(self, seed, *, warnings=0, settings=None, trace=True):
        run = {"mode": 8, "balance_design": self.spec["design"], **self.spec["fixed"]}
        self.log.start(self.idle, run | (settings or {}), self.schema)
        key = self.log.current["id"]
        self.log.report(
            replace(
                self.idle,
                run=self.idle.tick,
                tick=self.idle.tick + 400,
                warnings=warnings,
            )
        )
        if trace:
            self.log.capture(key, synthetic(seed))
        self.log.pending.join()
        return key

    def save(self, rig, **changes):
        hardware.edit({**rig, "action": "save"} | changes, self.rig | rig)
        return motor_schema.load()["hardware"]

    def test_independent_prediction_and_running_estimate(self):
        first = self.record(22)
        second = self.record(17)
        self.assertEqual(self.log.last_capture, second)
        snapshot = pendulum_evidence.snapshot(self.log)
        json.dumps(snapshot, allow_nan=False)
        check = snapshot["latest"]["comparison"]
        self.assertLess(check["prior_ma"], check["nominal_ma"])
        for key in ("inertia_kg_m2", "drag_nm", "hinge_damping_nm_s"):
            self.assertEqual(snapshot["prior"][key]["sources"], [first])
            updated = snapshot["estimates"][key]
            self.assertEqual(updated["sources"], [first, second])
            self.assertEqual(updated["value"], (updated["low"] + updated["high"]) / 2)
        self.assertAlmostEqual(
            snapshot["estimates"]["inertia_kg_m2"]["value"], 0.04, delta=0.002
        )

    def test_limited_short_and_missing_sweeps_are_excluded(self):
        clean = self.record(17)
        self.record(18, warnings=64)
        self.record(19, settings={"min_span": 10})
        missing = self.record(20, trace=False)
        data = pendulum_evidence.snapshot(self.log)
        self.assertEqual(data["skipped"][0]["id"], missing)
        self.assertEqual(data["latest_id"], data["history"][0]["id"])
        self.assertIn("zero", data["next"])
        self.assertEqual(data["estimates"]["drag_nm"]["sources"], [clean])
        self.assertIn("span", data["history"][0]["issues"][0])
        self.assertIn("limiting", data["history"][1]["issues"][0])

    def test_replay_does_not_pool_or_relabel_other_rigs(self):
        key = self.record(17, settings={"holdout": 800})
        old = self.log.read(key)["runs"][0]
        saved = self.save(self.rig, values=self.rig["values"] | {"tip_g": 25})
        data = pendulum_evidence.snapshot(self.log, key)
        self.assertFalse(saved["matches"])
        self.assertFalse(data["runs"][0]["same"])
        self.assertEqual(data["estimates"], {})
        self.assertGreater(data["replay"]["nominal"]["inertia_kg_m2"], 0.037)
        self.assertEqual(data["replay"]["holdout"], 1000)
        self.assertEqual(old, self.log.read(key)["runs"][0])
        self.assertEqual(
            pendulum_fit.recorded(old, motor_schema.load()), self.rig["values"]
        )
        with self.assertRaisesRegex(ValueError, "changed elsewhere"):
            hardware.edit({**self.rig, "action": "save"}, saved)

    def test_guard_and_recorded_provenance(self):
        rig = self.save(self.rig, measured=["joint_g"])
        settings = dict(self.schema["packet"], mode=8, **self.spec["fixed"])
        mark = {"zero": 0, "run": self.idle.run}
        motor.balance(motor_schema.load(), settings, mark, self.idle)
        self.schema = motor_schema.load()
        recorded = self.log.read(self.record(17))["runs"][0]["hardware"]
        self.assertEqual(recorded["measured"], ["joint_g"])
        self.save(rig, values=rig["values"] | {"joint_g": 51})
        schema = motor_schema.load()
        for stage in ("learn", "balance"):
            spec = schema["modes"][stage]
            command = dict(schema["packet"], mode=spec["wire"], **spec["fixed"])
            with self.assertRaisesRegex(ValueError, "Hardware differs"):
                motor.balance(
                    schema, command, mark, replace(self.idle, learning=stage == "learn")
                )

    def test_invalid_physical_values_never_replace_profile(self):
        keys = {k for group in self.rig["fields"].values() for k in group}
        self.assertEqual(keys, self.rig["values"].keys())
        for changes in (
            {"gear": False},
            {"nm_a": float("nan")},
            {"tip_g": -5},
            {"upper_mm": 20},
            {"lower_length_mm": 300},
            {"rotor_counts": 3.1},
            {"rotor_kg_m2": 0},
        ):
            with self.subTest(changes), self.assertRaises(ValueError):
                self.save(self.rig, values=self.rig["values"] | changes)
        self.assertFalse(hardware.CONFIG.exists())
