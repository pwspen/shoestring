"""Physical form limits, persisted values and live requests share the same rules."""

import json
import tempfile
import unittest
from copy import deepcopy
from pathlib import Path
from unittest.mock import patch

from robot.dashboard import motor, motor_schema, motor_settings
from robot.dashboard.gravity import Sweep
from tests.dashboard.rust_motor_test import RUN


class MotorSchemaTest(unittest.TestCase):
    def test_invalid_policy_fails_before_opening_usb(self):
        original = motor_schema.source()
        for path, value in [
            ("gravity.sweep.turns", True),
            ("gravity.sweep.turns", 0),
            ("gravity.fit.minimum_turns", 0),
            ("gravity.fit.minimum_turns", 4),
            ("gravity.sweep.pause_ms", 500),
            ("gravity.fit.min_r2", float("nan")),
            ("motion.snaps.position_tolerance_deg", 0),
            ("telemetry.poll_hz", 0),
            ("supervision.feedback_age_ms", 120),
            ("supervision.hold_ms", 200),
            ("display.windows_s", [1, 2]),
            ("identification.electrical.discard_periods", 8),
            ("history.max_runs", -1),
            ("history.typo", 100),
        ]:
            with self.subTest(path=path), self.assertRaises(ValueError):
                source = deepcopy(original)
                table = source
                *keys, key = path.split(".")
                for group in keys:
                    table = table[group]
                table[key] = value
                motor_schema.compile_schema(source)
        with (
            patch.object(motor, "connect") as usb,
            self.assertRaisesRegex(ValueError, "Reload"),
        ):
            motor.Motor().request({"action": "connect", "revision": "old"})
        usb.assert_not_called()

    def test_shared_policy_for_session_and_both_pages(self):
        original = motor_schema.CONFIG_PATH.read_text()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "motor.toml"
            path.write_text(
                original.replace(
                    "position_tolerance_deg = 2", "position_tolerance_deg = 1.5"
                )
            )
            original_session = motor_schema.SESSION_PATH.read_text()
            session_file = Path(directory) / "session.toml"
            session_file.write_text(
                motor_schema.SESSION_PATH.read_text()
                .replace("poll_hz = 50", "poll_hz = 25")
                .replace("hold_ms = 160", "hold_ms = 150")
                .replace("window_s = 10", "window_s = 3")
            )
            with (
                patch.object(motor_schema, "CONFIG_PATH", path),
                patch.object(motor_schema, "SESSION_PATH", session_file),
            ):
                session = motor.Motor()
                session._configure()
                self.assertEqual(session.samples.maxlen, 10)
                self.assertEqual(session.telemetry["gap_ticks"], 1200)
                self.assertEqual(session.schema["snap_margin"], 91.5)
                for history in (False, True):
                    page = motor_schema.render(
                        "{{hold_ms}} {{windows}} {{averages}}", history=history
                    )
                    self.assertIn('150 ms <option value="3" selected>', page)
                    self.assertIn(
                        'value="0" selected' if history else 'value="1000" selected',
                        page,
                    )
                session_file.write_text(original_session)
                self.assertEqual(session.supervision["hold_ms"], 150)
                session._configure()
                self.assertEqual(session.supervision["hold_ms"], 160)

    def test_saved_dwell_is_never_used_as_a_period(self):
        schema = motor_schema.load()
        data = deepcopy(schema["defaults"])
        gravity = data["modes"]["gravity"]
        del data["modes"]["oscillate"]
        del gravity["period"]
        gravity.update(dwell=500, **{"up-speed": 50000})
        with (
            tempfile.TemporaryDirectory() as directory,
            patch.object(motor_settings, "CONFIG", Path(directory) / "prefs.json"),
        ):
            motor_settings.CONFIG.write_text(json.dumps(data))
            loaded = motor_settings.load()
            self.assertEqual(
                loaded["modes"]["oscillate"], schema["defaults"]["modes"]["oscillate"]
            )
            profile = loaded["modes"]["gravity"]
            self.assertNotIn("dwell", profile)
            self.assertEqual(profile["period"], 1000)
            self.assertEqual(profile["up-speed"], 50000)
            profile["period"] = 1300
            motor_settings.save(loaded)
            self.assertEqual(motor_settings.load(), loaded)

    def test_mode_round_trip_without_live_commands(self):
        schema = motor_schema.load()
        data = deepcopy(schema["defaults"])
        data["shared"]["b0"] = 14500
        for name in data["modes"]:
            data["mode"] = name
            self.assertEqual(
                data,
                motor_schema.validate_preferences(json.loads(json.dumps(data)), schema),
            )
        for name, bad in (
            ("gravity", {"sweep": 1999}),
            ("gravity", {"sweep": -15001}),
            ("gravity", {"up-speed": 60001}),
            ("gravity", {"move": 1000}),
            ("velocity", {"rpm": 60001}),
            ("velocity", {"mrpm": 3000.0}),
            ("position", {"move": -10000}),
            ("torque", {"torque": -201}),
            ("impedance", {"angle": 100}),
            ("impedance", {"feed": 0}),
            ("impedance", {"velocity": 2000}),
            ("impedance", {"stiffness": 20001}),
            ("impedance", {"damping": -1}),
        ):
            with self.subTest(name=name, bad=bad), self.assertRaises(ValueError):
                invalid = deepcopy(data)
                invalid["modes"][name].update(bad)
                motor_schema.validate_preferences(invalid, schema)

    def test_edit_limits_in_display_units(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "motor.toml"
            original = motor_schema.CONFIG_PATH.read_text()
            path.write_text(original)
            with patch.object(motor_schema, "CONFIG_PATH", path):
                motor.settings(dict(RUN, cp=5000))
                changed = (
                    original.replace("max=100, default=0.55", "max=3, default=0.55")
                    .replace("min_abs=2, max=15", "min_abs=3, max=22")
                    .replace("max=20, default=0.5", "max=2, default=0.5")
                )
                path.write_text(changed)
                schema = motor_schema.load()
                self.assertIn('max="3"', motor_schema.render("{{cp-bounds}}"))
                self.assertEqual(schema["fields"]["sweep"]["max"], 22)
                Sweep(1, dict(RUN, goal=20000), 1000, schema)
                with self.assertRaises(ValueError):
                    Sweep(1, dict(RUN, goal=2500), 1000, schema)
                with self.assertRaises(ValueError):
                    motor.settings(dict(RUN, cp=5000))
                data = deepcopy(schema["defaults"])
                data["shared"]["cp"] = 5000
                with self.assertRaises(ValueError):
                    motor_schema.validate_preferences(data, schema)
                saved = Path(directory) / "config.json"
                saved.write_text(json.dumps(data))
                with patch.object(motor_settings, "CONFIG", saved):
                    result = motor_settings.load()
                    self.assertIn("Current P", result["review"])
                    self.assertEqual(result["settings"], data)
                    with self.assertRaises(ValueError):
                        motor_settings.save(data)
                target = {
                    "angle": 0,
                    "velocity": 0,
                    "feed": 0,
                    "damping": 0,
                    "stiffness": 2001,
                }
                with self.assertRaises(ValueError):
                    motor.setpoint(target, RUN, schema)
                path.write_text(original.replace("max=7000", "max=9000"))
                with self.assertRaisesRegex(ValueError, "firmware"):
                    motor_schema.load()
