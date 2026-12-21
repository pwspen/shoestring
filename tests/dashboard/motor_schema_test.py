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
    def test_six_mode_round_trip_without_live_commands(self):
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
            path = Path(directory) / "limits.toml"
            original = motor_schema.LIMITS.read_text()
            path.write_text(original)
            with patch.object(motor_schema, "LIMITS", path):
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
