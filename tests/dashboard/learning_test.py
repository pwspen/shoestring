"""A complete run, its unseen tail, and what the next command actually sends."""

import time
import unittest
from collections import deque
from dataclasses import replace

from robot import protocol
from robot.dashboard import fitting, hardware, learning, motor_runs, motor_schema
from robot.dashboard.motor import Motor
from robot.firmware_limits import OUTPUT_COUNTS
from robot.rust_report import Sample
from tests.dashboard.fitting_test import arc, recorded
from tests.dashboard.rust_motor_test import IDLE, RUN, checked
from tests.dashboard.setups import edit, files


class LearningTest(unittest.TestCase):
    def setUp(self):
        self.path = self.enterContext(files())
        edit(
            action="save",
            id=None,
            kind="rod",
            name="Test rod",
            values=hardware.STARTING_MOTOR
            | hardware.STARTING["rod"]
            | {"rod_length_mm": 1050, "rod_mass_g": 3, "tip_g": 47},
            measured=[],
        )
        self.schema = motor_schema.load()
        self.setup = self.schema["hardware"]
        self.run = arc("rod")
        self.records = recorded(turns=0)

    def test_each_mode_uses_the_same_validation(self):
        for mode in self.schema["modes"].values():
            self.run["settings"]["mode"] = mode["wire"]
            result = learning.evaluate(self.run, self.schema, self.records)
            self.assertLess(result["after"], result["before"] / 4)
            self.assertAlmostEqual(result["terms"]["inertia"], 0.06, delta=0.002)
            self.assertAlmostEqual(result["terms"]["drag_nm"], 0.08, delta=0.003)
            self.assertAlmostEqual(result["down"] * 360 / OUTPUT_COUNTS, 37, delta=0.3)

    def test_short_runs_share_motion_only_within_the_encoder_frame(self):
        recent = deque(maxlen=3)

        def short(key, frequency, frame):
            run = arc(key, 0, frequency, frame=frame)
            run["samples"] = run["samples"][:200]
            return learning.evaluate(
                run, self.schema, recorded(0, frequency, turns=0)[:4000], recent
            )

        with self.assertRaisesRegex(ValueError, "Too little motion"):
            short("one", 0.2, "a.0")
        result = short("two", 0.23, "a.0")
        self.assertEqual(result["training"], ["one", "two"])
        self.assertIn("terms", result)
        with self.assertRaisesRegex(ValueError, "Too little motion"):
            short("three", 0.2, "b.0")

    def test_held_out_current_can_veto_and_cannot_train(self):
        first = learning.evaluate(self.run, self.schema, self.records)
        self.records["q"][-4200:] -= 0.05
        previous = self.path.read_bytes()
        result = learning.learn(self.run, self.schema, self.records)
        self.assertIn("reason", result)
        self.assertNotIn("terms", result)
        self.assertLess(first["after"], result["after"])
        self.assertGreater(result["after"], result["before"])
        self.assertEqual(self.path.read_bytes(), previous)

    def test_incomplete_motion_and_mismatched_angle_are_rejected(self):
        for bad in (
            {"gaps": True},
            {"lost": 1},
            {"outcome": "Fault · SPEED"},
            {"settings": self.run["settings"] | {"marked_down": 0}},
        ):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                learning.learn(self.run | bad, self.schema, self.records)
        for records in (None, self.records[:3000]):
            with self.assertRaises(ValueError):
                learning.learn(self.run, self.schema, records)
        self.assertEqual(self.setup, hardware.installed())

    def test_keep_unresolved_and_out_of_bounds_terms(self):
        values = {
            "inertia": 0.04,
            "gravity_nm": 0.7,
            "bias_nm": 0.2,
            "viscous": 0.02,
            "drag_nm": 0.1,
        }
        std = dict.fromkeys(values, 0.001) | {"drag_nm": None}
        self.assertEqual(
            learning.candidate(self.setup, fitting.Fit(values, std)), {"viscous": 0.02}
        )

    def test_a_late_fit_cannot_overwrite_a_hardware_edit(self):
        edit(action="install", id="motor")
        with self.assertRaisesRegex(ValueError, "Hardware changed"):
            learning.learn(self.run, self.schema, self.records)
        self.assertNotIn("fitted", hardware.installed())

    def test_last_log_block_to_next_run_in_same_session(self):
        log = motor_runs.RunLog(self.path.with_suffix(".sqlite3"))
        self.addCleanup(log.close)
        motor = Motor(log)
        motor._configure()
        idle = replace(Sample.parse(IDLE), epoch=0, origin=0)
        settings = RUN | {"encoder_frame": f"{motor.frame}.0"}
        key = log.start(idle, settings, self.schema)
        for i, row in enumerate(self.run["samples"]):
            sample = replace(
                idle,
                run=idle.tick,
                gate_off=False,
                **(row | {"tick": idle.tick + row["tick"]}),
            )
            log.report(sample)
            if i % 100 == 0:
                log.pending.join()
        log.report(replace(idle, run=idle.tick, tick=sample.tick + 400))
        log.pending.join()
        self.assertIsNone(log.lesson)
        log.record(key, self.records.tobytes())
        log.pending.join()
        log.fitter.submit(lambda: None).result(timeout=5)
        result = log.lesson
        self.assertIn("terms", result)
        history = log.read(key)["runs"][0]
        self.assertEqual(history["lesson"], result)
        self.assertEqual(history["hardware"], hardware.snapshot(self.setup))
        self.assertEqual(motor.schema["hardware"], self.setup)
        config = RUN | {"duration": 2000}
        motor.samples.append(checked(motor, config, idle))
        motor.received = time.monotonic()
        packet = motor._command(
            "start",
            {"tick": idle.tick, "identity": motor.profile.identity, "settings": config},
        )
        updated = hardware.installed()
        self.assertNotEqual(updated["gain"], self.setup["gain"])
        model = hardware.model(updated, result["down"])
        self.assertGreater(model["gravity"], 0)
        self.assertTrue(packet.endswith(protocol.encode("model", model)))
        self.assertEqual(motor.schema["revision"], self.schema["revision"])
        # Reconnecting keeps the physical terms but cannot recover the shaft turn.
        other = Motor(log)
        other._configure()
        other.config = RUN
        other._learned(idle)
        self.assertEqual(other._model(idle)["gravity"], 0)
        self.assertEqual(other._model(idle)["b0"], model["b0"])
