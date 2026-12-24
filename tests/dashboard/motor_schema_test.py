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
            ("gravity.sweep.restart_timeout_ms", 0),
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
        del gravity["snap_period"], gravity["snap_speed"]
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
            self.assertEqual(profile["snap_period"], 1000)
            self.assertEqual(profile["snap_speed"], 50000)
            profile["snap_period"] = 1300
            motor_settings.save(loaded)
            self.assertEqual(motor_settings.load(), loaded)

    def test_one_ramp_for_velocity_sweep_and_oscillation_only(self):
        schema = motor_schema.load()
        defaults = schema["defaults"]
        self.assertEqual(schema["packet"]["ramp"], defaults["shared"]["ramp"])
        for name, mode in schema["modes"].items():
            self.assertNotIn("ramp", defaults["modes"][name])
            self.assertEqual(
                "ramp" in mode["active"], name in ("velocity", "gravity", "oscillate")
            )
        source = motor_schema.source()
        source["defaults"]["velocity"]["ramp"] = 2
        with self.assertRaisesRegex(ValueError, "ramp"):
            motor_schema.compile_schema(source)

    def test_saved_ramps_migrate_on_read_and_flag_only_conflicts(self):
        data = motor_schema.load()["defaults"]
        data["shared"]["ramp"] = 1234
        old = deepcopy(data)
        del old["shared"]["ramp"]
        old["modes"]["velocity"]["accel"] = 1234
        old["modes"]["gravity"]["ramp"] = 1234
        old["modes"]["oscillate"]["ramp"] = 1234
        with (
            tempfile.TemporaryDirectory() as directory,
            patch.object(motor_settings, "CONFIG", Path(directory) / "prefs.json"),
        ):
            motor_settings.CONFIG.write_text(json.dumps(old))
            self.assertEqual(motor_settings.load(), data)
            old["modes"]["gravity"]["ramp"] = 2200
            old["modes"]["oscillate"]["ramp"] = 3000
            motor_settings.CONFIG.write_text(json.dumps(old))
            result = motor_settings.load()
            self.assertEqual(result["settings"], data)
            for value in (
                "Velocity supplied 1.234",
                "Gravity sweep used 2.2",
                "Oscillate used 3",
            ):
                self.assertIn(value, result["review"])
            self.assertEqual(json.loads(motor_settings.CONFIG.read_text()), old)
            motor_settings.save(result["settings"])
            self.assertEqual(motor_settings.load(), data)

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
            ("gravity", {"sweep_speed": 1999}),
            ("gravity", {"sweep_speed": -15001}),
            ("gravity", {"move": 1000}),
            ("velocity", {"target_speed": 60001}),
            ("velocity", {"speed": 3000.0}),
            ("velocity", {"ramp": 1500}),
            ("position", {"move": -10000}),
            ("torque", {"torque": -201}),
            ("impedance", {"angle": 100}),
            ("impedance", {"bias": 0}),
            ("impedance", {"velocity": 2000}),
            ("impedance", {"damping": -1}),
        ):
            with self.subTest(name=name, bad=bad), self.assertRaises(ValueError):
                invalid = deepcopy(data)
                invalid["modes"][name].update(bad)
                motor_schema.validate_preferences(invalid, schema)

    def test_signed_targets_have_no_form_minimum(self):
        # A browser blocks Hold on any input below its min, hidden or not,
        # and every signed target defaults to zero.
        fields = motor_schema.load()["fields"]
        for name, field in fields.items():
            with self.subTest(name):
                if field["limit"]:
                    self.assertIsNone(field["min"])
                else:
                    self.assertIsNotNone(field["min"])

    def test_edit_values_in_display_units(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "motor.toml"
            original = motor_schema.CONFIG_PATH.read_text()
            path.write_text(
                original.replace("current_p = 0.55", "current_p = 3").replace(
                    "min_speed = 2 ", "min_speed = 3 "
                )
            )
            with patch.object(motor_schema, "CONFIG_PATH", path):
                schema = motor_schema.load()
                self.assertEqual(schema["defaults"]["shared"]["current_p"], 3000)
                self.assertEqual(schema["fields"]["sweep_speed"]["min_abs"], 3)
                Sweep(1, dict(RUN, goal=20000), 1000, schema)
                with self.assertRaisesRegex(ValueError, "sweep_speed"):
                    Sweep(1, dict(RUN, goal=2500), 1000, schema)
                # Only the hardware ceiling caps a value, and errors name the key.
                data = deepcopy(schema["defaults"])
                data["shared"]["peak"] = 8000
                with self.assertRaisesRegex(
                    ValueError, r"peak = 8000 .*protection\.max_current_ma"
                ):
                    motor_schema.validate_preferences(data, schema)
                saved = Path(directory) / "config.json"
                saved.write_text(json.dumps(data))
                with patch.object(motor_settings, "CONFIG", saved):
                    result = motor_settings.load()
                    self.assertIn("peak", result["review"])
                    self.assertEqual(result["settings"], data)
                    with self.assertRaises(ValueError):
                        motor_settings.save(data)
                path.write_text(original.replace("peak = 200 ", "peak = 9000 ", 1))
                with self.assertRaisesRegex(ValueError, "max_current_ma"):
                    motor_schema.load()
                path.write_text(
                    original.replace("[defaults]\n", "[defaults]\nmystery = 1\n")
                )
                with self.assertRaisesRegex(ValueError, "mystery"):
                    motor_schema.load()
