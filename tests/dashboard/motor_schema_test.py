"""Physical form limits, persisted values and live requests share the same rules."""

import json
import tempfile
import unittest
from copy import deepcopy
from pathlib import Path
from unittest.mock import patch

from robot.dashboard import motor, motor_schema, motor_settings


class MotorSchemaTest(unittest.TestCase):
    def test_invalid_policy_fails_before_opening_usb(self):
        original = motor_schema.source()
        for path, value in [
            ("gravity.sweep.turns", True),
            ("gravity.sweep.turns", 0),
            ("gravity.fit.minimum_turns", 0),
            ("gravity.fit.minimum_turns", 4),
            ("formulas.seconds", 0),
            ("formulas.typo", "1"),
            ("gravity.fit.min_r2", float("nan")),
            ("gravity.sweep.settle_ms", 0),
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
                original.replace("ramp_tolerance_mrpm = 2", "ramp_tolerance_mrpm = 3")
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
                self.assertEqual(
                    session.schema["gravity"]["sweep"]["ramp_tolerance_mrpm"], 3
                )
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

    def test_constant_targets_become_formulas(self):
        schema = motor_schema.load()
        defaults = schema["defaults"]
        old = deepcopy(defaults)
        del old["formulas"]
        old["mode"] = "gravity"
        old["shared"] |= {"b0": 8000, "duration": 0, "response": 700}
        old["modes"]["velocity"] |= {"target_speed": -5500, "speed": 7000}
        old["modes"]["torque"]["torque"] = 50
        old["modes"]["position"]["move"] = 0
        old["modes"]["gravity"] = {"sweep_speed": 8000, "travel": 90000}
        with (
            tempfile.TemporaryDirectory() as directory,
            patch.object(motor_settings, "CONFIG", Path(directory) / "prefs.json"),
        ):
            self.assertIsNone(motor_settings.load())
            motor_settings.CONFIG.write_text(json.dumps(old))
            data = motor_settings.load()
            text = {name: draft["text"] for name, draft in data["formulas"].items()}
            self.assertEqual((text["velocity"], text["torque"]), ("-5.5", "0.05"))
            # A zero target asked for nothing, so the starting formula stays.
            self.assertEqual(text["position"], defaults["formulas"]["position"]["text"])
            self.assertEqual(data["mode"], schema["default_mode"])
            self.assertEqual(data["shared"]["response"], 700)
            self.assertNotIn("b0", data["shared"])
            self.assertEqual(data["modes"]["velocity"], {"speed": 7000})
            self.assertNotIn("gravity", data["modes"])
            data["formulas"]["velocity"]["text"] = "9*t"
            motor_settings.save(data)
            self.assertEqual(motor_settings.load(), data)

    def test_only_velocity_ramps(self):
        schema = motor_schema.load()
        defaults = schema["defaults"]
        self.assertEqual(schema["packet"]["ramp"], defaults["shared"]["ramp"])
        for name, mode in schema["modes"].items():
            self.assertEqual("ramp" in mode["active"], name == "velocity")
        source = motor_schema.source()
        source["defaults"]["velocity"]["ramp"] = 2
        with self.assertRaisesRegex(ValueError, "ramp"):
            motor_schema.compile_schema(source)

    def test_drafts_from_before_loop_play_once(self):
        schema = motor_schema.load()
        draft = {"text": "3*t", "unit": "rpm", "seconds": 2}
        old = {"shared": {}, "modes": {}, "formulas": {"velocity": draft}}
        data = motor_settings.upgrade(old, schema)
        motor_schema.validate_preferences(data, schema)
        self.assertEqual(data["formulas"]["velocity"], draft | {"loop": False})

    def test_formula_drafts_are_bounded_but_need_not_compile(self):
        schema = motor_schema.load()
        data = deepcopy(schema["defaults"])
        draft = data["formulas"]["impedance"]
        draft.update(text="5*sin(", unit="A", seconds=40)
        motor_schema.validate_preferences(data, schema)
        for bad in (
            {"text": "1" * 513},
            {"text": 5},
            {"unit": "rpm"},
            {"seconds": 0},
            {"seconds": 41},
            {"seconds": True},
            {"loop": 1},
            {"extra": 1},
        ):
            with self.subTest(bad), self.assertRaisesRegex(ValueError, "impedance"):
                invalid = deepcopy(data)
                invalid["formulas"]["impedance"] |= bad
                motor_schema.validate_preferences(invalid, schema)

    def test_mode_round_trip_without_live_commands(self):
        schema = motor_schema.load()
        data = deepcopy(schema["defaults"])
        for name in schema["modes"]:
            data["mode"] = name
            self.assertEqual(
                data,
                motor_schema.validate_preferences(json.loads(json.dumps(data)), schema),
            )
        for name, bad in (
            ("velocity", {"goal": 1000}),
            ("velocity", {"speed": 3000.0}),
            ("velocity", {"ramp": 1500}),
            ("impedance", {"angle": 100}),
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
            path.write_text(original.replace("current_p = 0.55", "current_p = 3"))
            with patch.object(motor_schema, "CONFIG_PATH", path):
                schema = motor_schema.load()
                self.assertEqual(schema["defaults"]["shared"]["current_p"], 3000)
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
