"""Independent motion and current signals for the passive rod estimator."""

import json
import math
import tempfile
import unittest
from dataclasses import asdict, replace
from pathlib import Path

from robot.dashboard import hardware, motor_model, motor_runs, motor_schema
from robot.rust_report import Sample
from tests.dashboard.motor_test import CONFIG, REPORT
from tests.dashboard.setups import bare

IDLE = Sample.parse(REPORT)


def trajectory(seconds=12, *, start=0, gain=145, gravity=80, up=0.9, hz=50):
    for i in range(seconds * hz):
        t = start + i / hz
        theta = 3.4 * math.sin(1.35 * t) + 0.45 * math.sin(3.8 * t)
        speed = 3.4 * 1.35 * math.cos(1.35 * t) + 0.45 * 3.8 * math.cos(3.8 * t)
        accel = -3.4 * 1.35**2 * math.sin(1.35 * t) - 0.45 * 3.8**2 * math.sin(3.8 * t)
        q = (
            1000 * accel / gain
            + 13 * speed
            + math.copysign(86, speed)
            - gravity * math.sin(theta - up)
            + 12
        )
        yield replace(
            IDLE,
            tick=(IDLE.tick + round(20000 * t)) % 2**32,
            run=IDLE.tick,
            state="drive",
            gate_off=False,
            ready=0,
            speed=round(speed * 30000 / math.pi),
            position=round(math.degrees(theta) * 1000) % 360000,
            q=round(q),
            d=0,
            headroom_mv=800,
            constraints=32,
        )


class RodModelTest(unittest.TestCase):
    def setUp(self):
        self.schema = bare()

    def model(self):
        return motor_model.RodModel(self.schema, 50, 600, IDLE.tick)

    def test_recovers_loaded_motion_across_wrap_and_ignores_requested_current(self):
        model = self.model()
        for s in trajectory():
            model.update(replace(s, tick=(s.tick - 90000) % 2**32, target=900))
        result = model.result
        json.dumps(result, allow_nan=False)
        self.assertAlmostEqual(result["gain"], 145, delta=2)
        self.assertAlmostEqual(result["viscous"], 13, delta=1)
        self.assertAlmostEqual(result["coulomb"], 86, delta=2)
        self.assertAlmostEqual(result["up"], math.degrees(0.9), delta=1)
        self.assertAlmostEqual(result["gravity"], 80, delta=1)
        self.assertAlmostEqual(result["bias"], 12, delta=1)
        self.assertLess(result["rms"], 2)

    def test_forgetting_changes_gain_and_unresolved_gravity_has_no_angle(self):
        self.schema["identification"]["rod"]["memory_s"] = 8
        model = self.model()
        for s in trajectory(10):
            model.update(s)
        self.assertAlmostEqual(model.result["gain"], 145, delta=2)
        for s in trajectory(10, start=10, gain=100, gravity=0):
            model.update(s)
        self.assertAlmostEqual(model.result["gain"], 100, delta=2)
        self.assertIsNone(model.result["up"])
        for s in trajectory(10, start=20):
            model.update(replace(s, speed=0))
        self.assertIn("reason", model.result)

    def test_inadequate_excitation_saturation_and_gaps(self):
        for changes in (
            {"constraints": 1},
            {"constraints": 2},
            {"constraints": 8},
            {"headroom_mv": 0},
            {"d": 300},
            {"state": "offsets"},
        ):
            model = self.model()
            for s in trajectory(1):
                model.observe(replace(s, **changes))
            self.assertFalse(model.rows)
        model = self.model()
        for s in list(trajectory(1))[::2]:
            model.observe(s)
        self.assertFalse(model.rows)
        for s in trajectory(6, start=1):
            model.update(
                replace(s, speed=abs(s.speed)) if s.speed > 0 else replace(s, speed=0)
            )
        self.assertIn("reason", model.result)

    def test_recording_replay_and_reset(self):
        self.schema["identification"]["rod"]["memory_s"] = 4
        with tempfile.TemporaryDirectory() as directory:
            log = motor_runs.RunLog(Path(directory) / "runs.db")
            try:
                log.start(IDLE, CONFIG, self.schema)
                for s in trajectory(6):
                    log.report(s)
                log.report(replace(IDLE, run=IDLE.tick, tick=s.tick + 400))
                log.pending.join()
                run = log.read(log.read()["runs"][0]["id"])["runs"][0]
                self.assertAlmostEqual(log.model.result["gain"], 145, delta=2)
                self.assertEqual(log.model.result, motor_model.replay(run, self.schema))
                self.assertIsNone(
                    motor_model.replay(dict(run, outcome="Disconnected"), self.schema)
                )
                log.start(IDLE, CONFIG, self.schema)
                self.assertIsNone(log.model.result)
                log.start(IDLE, dict(CONFIG, mode=4), self.schema)
                self.assertIsNone(log.model)
            finally:
                log.close()

    def test_a_rigid_rod_is_never_fitted_to_other_hardware(self):
        run = {
            "settings": CONFIG,
            "outcome": "Idle",
            "samples": [],
            "run": IDLE.tick,
        }
        self.assertIsNone(motor_model.replay(run, self.schema))
        links = hardware.snapshot(motor_schema.load()["hardware"])
        self.assertIsNone(motor_model.replay(run | {"hardware": links}, self.schema))

    def test_saved_run_uses_recorded_polling_rate(self):
        run = {
            "run": IDLE.tick,
            "poll_hz": 25,
            "gap_ticks": 1200,
            "hardware": hardware.snapshot(self.schema["hardware"]),
            "settings": CONFIG,
            "outcome": "Idle",
            "samples": [asdict(s) for s in trajectory(hz=25)],
        }
        result = motor_model.replay(run, self.schema)
        self.assertAlmostEqual(result["gain"], 145, delta=4)
