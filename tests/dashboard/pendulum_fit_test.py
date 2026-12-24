"""Synthetic hanging sweeps with known loads and encoder quantization."""

import unittest
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np

from robot.control.balance_design import assembly
from robot.dashboard import (
    motor,
    motor_fit,
    motor_runs,
    motor_schema,
    observer,
    pendulum_fit,
)
from robot.rust_report import Sample
from tests.dashboard.rust_motor_test import IDLE


def synthetic(seed=17):
    # Integrate the two simultaneous equations with a different inertia and
    # friction from the nominal controller. Only counts and mean Iq reach fit.
    _, (_, b, d, g, h) = assembly(motor_schema.BALANCE_PATH.read_bytes())
    a = 0.04
    x = y = v = w = 0.0
    counts = 0
    words = []
    rng = np.random.default_rng(seed)
    for i in range(4000):
        t = i / 1000
        iq = 0.16 * np.sin(2 * np.pi * t * (0.45 + 0.30 * t)) - 1.6 * x - 0.19 * v
        hinge = 0.003 * (w - v)
        lower = iq - g * x - 0.11 * np.tanh(v / 0.1) + hinge
        upper = -h * y - hinge
        v += 0.001 * (d * lower - b * upper) / (a * d - b * b)
        w += 0.001 * (a * upper - b * lower) / (a * d - b * b)
        x += 0.001 * v
        y += 0.001 * w
        new = round(x / observer.RAD + rng.normal(0, 0.55))
        measured = round((iq + rng.normal(0, 0.005)) * 20000)
        words.append(((measured << 9) | ((new - counts) & 511)) & 0xFFFFFFFF)
        counts = new
    return words


class LearningTest(unittest.TestCase):
    def setUp(self):
        folder = self.enterContext(TemporaryDirectory())
        self.enterContext(
            patch(
                "robot.dashboard.learning_settings.CONFIG",
                Path(folder) / "learning.toml",
            )
        )
        self.schema = motor_schema.load()
        spec = self.schema["modes"]["learn"]
        self.design = spec["design"]
        self.settings = dict(self.schema["packet"], mode=8, **spec["fixed"])
        self.run = {
            "settings": dict(self.settings, balance_design=self.design),
            "samples": [],
            "outcome": "Time limit",
        }

    def test_gate_check_must_match(self):
        idle = Sample.parse(IDLE.strip() + f" LEARN2 {self.design} 0".encode())
        mark = {"zero": 0, "run": idle.run}
        self.assertTrue(idle.learning)
        with self.assertRaisesRegex(ValueError, "Update the XDrive"):
            motor.balance(
                self.schema, self.settings, mark, replace(idle, tunable=False)
            )
        _, packet = motor.balance(self.schema, self.settings, mark, idle)
        self.assertTrue(packet.startswith("8 0 200 10000 1000 4000 "))
        with self.assertRaises(ValueError):
            motor.balance(self.schema, dict(self.settings, mode=7), mark, idle)
        with self.assertRaises(ValueError):
            motor.balance(self.schema, dict(self.settings, peak=250), mark, idle)

    def test_downsampled_identification(self):
        raw = np.asarray(synthetic(), dtype=np.uint32).reshape(-1, 10)
        counts = (((raw.astype(np.int64) + 256) & 511) - 256).sum(axis=1)
        current = np.rint((raw.view(np.int32) >> 9).mean(axis=1)).astype(np.int64)
        words = (((current << 12) | (counts & 4095)) & 0xFFFFFFFF).tolist()
        self.run["settings"].update(sample_rate=100, holdout=800, min_span=1)
        result = pendulum_fit.identify(self.run | {"trace": words})
        self.assertIn("Improved", result["Assessment"])
        self.assertAlmostEqual(
            float(result["Lower inertia · kg·m²"].split()[0]), 0.04, delta=0.005
        )

    def test_identification(self):
        idle = Sample.parse(IDLE)
        with TemporaryDirectory() as folder:
            log = motor_runs.RunLog(Path(folder) / "history.sqlite3")
            try:
                log.start(idle, self.run["settings"], self.schema)
                key = log.current["id"]
                log.report(
                    replace(
                        idle,
                        run=idle.tick,
                        tick=idle.tick + 400,
                        state="drive",
                        gate_off=False,
                        learning=True,
                        upper_mdeg=250,
                    )
                )
                log.report(replace(idle, run=idle.tick, tick=idle.tick + 800))
                log.capture(key, synthetic())
            finally:
                log.close()
            result = motor_fit.analyze(log, [key])
            self.assertEqual(log.motion_traces(), [])
        for key, expected, delta in [
            ("Lower inertia", 0.04, 0.003),
            ("Motor drag", 0.11, 0.01),
            ("Hinge damping", 3, 0.7),
        ]:
            value = next(v for k, v in result.items() if k.startswith(key))
            self.assertAlmostEqual(float(value.split()[0]), expected, delta=delta)
        self.assertIn("Improved", result["Assessment"])

    def test_rejects_still_and_incomplete(self):
        for values in [{"trace": [0] * 4000}, {"trace": [0] * 3500}]:
            with self.assertRaises(ValueError):
                pendulum_fit.identify(self.run | values)

    def test_reports_limiting_instead_of_refusing(self):
        raw = np.asarray(synthetic(), dtype=np.uint32).reshape(-1, 10)
        counts = (((raw.astype(np.int64) + 256) & 511) - 256).sum(axis=1)
        current = np.rint((raw.view(np.int32) >> 9).mean(axis=1)).astype(np.int64)
        words = (((current << 12) | (counts & 4095)) & 0xFFFFFFFF).tolist()
        self.run["settings"].update(sample_rate=100, holdout=800, min_span=1)
        limited = self.run | {
            "trace": words,
            "samples": [{"warnings": 64, "constraints": 0}],
        }
        result = pendulum_fit.identify(limited)
        self.assertIn("limiting", result["Limiting"])
        self.assertIn("Held-out R²", result)
