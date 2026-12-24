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
        # Hardware ceilings, the recording and the fit's own needs only.
        for changes in [
            {"sample_hz": 300},
            {"duration_ms": 30000},
            {"peak_ma": 7001},
            {"axis_v": 9.7},
            {"sustained_ma": 201},
            {"amplitude_a": -0.1},
            {"fade_ms": 0},
            {"holdout_ms": 2600},
            {"start_hz": 0},
            {"upper_stop_deg": 0},
            {"travel_deg": 0.5},
            {"speed_rpm": True},
        ]:
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.save(**changes)
        self.assertEqual(before, settings.CONFIG.read_bytes())

    def test_no_per_mode_ceilings(self):
        new = self.save(
            peak_ma=1000,
            sustained_ma=800,
            amplitude_a=0.9,
            travel_deg=90,
            speed_rpm=60,
            start_hz=3,
            end_hz=0.5,
            fade_ms=4000,
            upper_stop_deg=60,
        )
        self.assertEqual(new["fixed"]["travel"], 90000)
        self.assertTrue(new["suffix"].endswith(" 60000"))

    def test_missing_keys_take_defaults(self):
        settings.CONFIG.write_text("[learning]\nduration_ms = 3000\n")
        values = settings.load(self.host)["values"]
        self.assertEqual(values["duration_ms"], 3000)
        self.assertEqual(values["upper_stop_deg"], 30)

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
            "TEST RUST1 50001 8 30000 450 2800 160 1600 190 500 100 30000",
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
