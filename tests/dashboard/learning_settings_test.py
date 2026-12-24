"""Local Learn links settings and gate-off command revision checks."""

import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from robot.dashboard import learning_settings as settings
from robot.dashboard import motor, motor_schema
from robot.rust_report import Sample
from tests.dashboard.rust_motor_test import IDLE


class LearningSettingsTest(unittest.TestCase):
    def setUp(self):
        folder = self.enterContext(TemporaryDirectory())
        self.enterContext(
            patch.object(settings, "CONFIG", Path(folder) / "learning.toml")
        )
        self.spec = motor_schema.load()["modes"]["learn"]
        self.values = self.spec["values"]
        self.version = self.spec["version"]
        self.host = self.spec["defaults_learn"]

    def save(self, **changes):
        return settings.save(
            {"values": self.values | changes, "version": self.version}, self.host
        )

    def test_atomic_settings(self):
        new = self.save(duration_ms=30000, sample_hz=100, fade_ms=500)
        self.assertEqual(new, settings.load(self.host))
        before = settings.CONFIG.read_bytes()
        with self.assertRaisesRegex(ValueError, "elsewhere"):
            self.save(start_hz=0.6)
        self.version = new["version"]
        for changes in [
            {"sample_hz": 300},
            {"duration_ms": 30000},
            {"peak_ma": 201},
            {"peak_ma": 150},
            {"amplitude_a": 0.181},
            {"fade_ms": 2001},
            {"holdout_ms": 2600},
            {"start_hz": 3},
            {"travel_deg": 0.5},
            {"speed_rpm": True},
        ]:
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.save(**changes)
        self.assertEqual(before, settings.CONFIG.read_bytes())

    def test_change_while_connected(self):
        m = motor.Motor()
        m._configure()
        new = self.save(duration_ms=30000, sample_hz=100, fade_ms=500)
        idle = Sample.parse(IDLE)
        m.samples.append(idle)
        m.received = time.monotonic()
        data = {"tick": idle.tick, "learn": True, "learn_version": new["version"]}
        self.assertEqual(
            m._command("test", data),
            "TEST RUST1 50001 8 30000 450 2800 160 1600 190 500 100",
        )
        m.samples.append(
            Sample.parse(IDLE.strip() + f" LEARN2 {self.spec['design']} 0".encode())
        )
        data.update(
            settings={**m.schema["packet"], "mode": 8, **new["fixed"]},
            balance={"zero": 0, "run": idle.run},
        )
        self.assertTrue(m._command("start", data).endswith(" " + new["suffix"]))
        self.assertEqual(m.config["sample_hz"], 100)
        self.version = new["version"]
        self.save()
        with self.assertRaisesRegex(ValueError, "changed"):
            m._command("start", data)
        with self.assertRaisesRegex(ValueError, "Rehearse"):
            m._command("start", data | {"learn_version": self.spec["version"]})
