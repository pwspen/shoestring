"""Configurations keep one motor, migrate the old rig and version every edit."""

import json
import math
import unittest
from pathlib import Path
from unittest.mock import patch

from robot.dashboard import hardware, motor_schema
from tests.dashboard.setups import edit, files


class HardwareTest(unittest.TestCase):
    def setUp(self):
        self.path = self.enterContext(files())
        self.first = motor_schema.load()["hardware"]

    def test_installed_kind_supplies_gain_and_modes(self):
        # A free upper link carries part of the load, a rigid one all of it.
        a, b, d, _, _ = hardware.mechanics("pendulum", self.first["values"])
        self.assertAlmostEqual(self.first["gain"], 1 / (a - b * b / d))
        self.assertGreater(self.first["gain"], 1 / a)
        motor = edit(action="install", id="motor")
        self.assertAlmostEqual(motor["gain"], 1 / (8e-5 * 64))
        schema = motor_schema.load()
        self.assertNotIn("balance", schema["modes"])
        self.assertNotIn("learn", schema["modes"])
        for name in ("velocity", "position"):
            self.assertEqual(schema["modes"][name]["fixed"], {"b0": 19531})
        back = edit(action="install", id="pendulum")
        self.assertEqual(back["version"], self.first["version"])
        self.assertIn("balance", motor_schema.load()["modes"])

    def test_rod_inertia_and_gravity(self):
        values = self.first["kinds"]["rod"]["values"] | {
            "rod_length_mm": 400.0,
            "rod_mass_g": 200.0,
            "rod_offset_mm": 100.0,
            "tip_g": 50.0,
        }
        rod = edit(action="save", kind="rod", name=" Rod ", values=values, measured=[])
        inertia, _, _, gravity, _ = hardware.mechanics("rod", rod["values"])
        expected = 8e-5 * 64 + 0.2 * (0.16 / 12 + 0.01) + 0.05 * 0.09
        self.assertAlmostEqual(inertia, expected)
        self.assertAlmostEqual(gravity, 9.80665 * (0.2 * 0.1 + 0.05 * 0.3))
        self.assertEqual(rod["name"], "Rod")
        with self.assertRaisesRegex(ValueError, "middle"):
            edit(
                action="save",
                id=rod["id"],
                kind="rod",
                name="Rod",
                values=values | {"rod_offset_mm": 201.0},
                measured=[],
            )

    def test_motor_constants_are_shared_and_provenance_is_kept(self):
        values = self.first["values"] | {"nm_a": 1.2, "tip_g": 25.0}
        changed = edit(
            action="save",
            id="pendulum",
            kind="pendulum",
            name="Double pendulum",
            values=values,
            measured=["nm_a", "tip_g"],
        )
        self.assertNotEqual(changed["version"], self.first["version"])
        self.assertFalse(changed["matches"])
        motor = edit(action="install", id="motor")
        self.assertEqual(motor["values"]["nm_a"], 1.2)
        self.assertEqual(motor["measured"], ["nm_a"])
        self.assertNotIn("tip_g", motor["values"])

    def test_fitted_terms_replace_dimensions_but_not_the_controller_gain(self):
        first = self.first
        save = {"action": "save", "id": first["id"], "kind": first["kind"]}
        save |= {"name": first["name"], "values": first["values"], "measured": []}
        fitted = {"inertia": 0.05, "gravity_nm": 0.9, "bias_nm": -0.01}
        self.assertNotIn("fitted", hardware.snapshot(first))
        done = edit(**save, fitted=fitted)
        self.assertEqual(done["fitted"], fitted)
        self.assertNotEqual(done["version"], first["version"])
        self.assertEqual(done["gain"], first["gain"])
        self.assertTrue(done["matches"])
        terms = hardware.dynamics(hardware.snapshot(done))
        self.assertEqual({k: terms[k] for k in fitted}, fitted)
        # Motor terms follow the motor. The load's stay with it.
        self.assertEqual(
            edit(action="install", id="motor")["fitted"], {"bias_nm": -0.01}
        )
        self.assertEqual(edit(action="install", id="pendulum")["fitted"], fitted)
        renamed = edit(**save | {"name": "Rig"})
        self.assertEqual(renamed["fitted"], fitted)
        # Other dimensions are another load.
        values = first["values"] | {"tip_g": first["values"]["tip_g"] + 10}
        moved = edit(**save | {"values": values}, fitted=fitted)
        self.assertEqual(moved["fitted"], {"bias_nm": -0.01})
        self.assertFalse(hardware.same_load(first, moved))
        self.assertNotIn("fitted", edit(**save, fitted={}))
        for bad in ({"mass": 1}, {"viscous": -1}, {"inertia": 1e-5}, {"inertia": True}):
            with self.subTest(bad), self.assertRaises(ValueError):
                edit(**save, fitted=bad)

    def test_old_rig_file_becomes_the_first_configuration(self):
        old = self.path.with_name("rig.json")
        values = self.first["values"] | {"lower_mm": 297.0, "upper_mm": 457.0}
        old.write_text(
            json.dumps({"values": values, "measured": ["nm_a"], "verified": 7})
        )
        with patch.object(hardware, "LEGACY", Path(old)):
            loaded = motor_schema.load()["hardware"]
            self.assertEqual(loaded["values"], values)
            self.assertEqual((loaded["measured"], loaded["verified"]), (["nm_a"], 7))
            self.assertFalse(self.path.exists())
            edit(action="install", id="motor")
            old.unlink()
            again = edit(action="install", id="pendulum")
        self.assertEqual(again["version"], loaded["version"])

    def test_edits_are_checked_before_writing(self):
        save = {
            "action": "save",
            "id": "pendulum",
            "kind": "pendulum",
            "name": "Double pendulum",
            "values": self.first["values"],
            "measured": [],
        }
        for bad in (
            {"version": "old"},
            {"action": "explode"},
            {"action": "delete", "id": "gone"},
            {"action": "install", "id": None},
            {"kind": "motor"},
            {"kind": "capstan"},
            {"name": " "},
            {"name": "x" * 61},
            {"name": "Bare motor"},
            {"measured": ["mass"]},
            {"values": {}},
            {"values": self.first["values"] | {"nm_a": math.inf}},
            {"values": self.first["values"] | {"nm_a": 0.0}},
        ):
            with self.subTest(bad), self.assertRaises(ValueError):
                edit(**save | bad)
        self.assertFalse(self.path.exists())
        left = edit(action="delete", id="pendulum")
        self.assertEqual(left["id"], "motor")
        with self.assertRaisesRegex(ValueError, "at least one"):
            edit(action="delete", id="motor")
