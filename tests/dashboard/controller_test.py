"""Offline controller preparation, deployment leases and postflight state."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from robot.control import balance_design, swing
from robot.dashboard import controller, hardware, motor, motor_schema
from robot.dashboard.swing_plans import Plan, Plans


class ControllerTest(unittest.TestCase):
    def setUp(self):
        folder = self.enterContext(tempfile.TemporaryDirectory())
        self.enterContext(
            patch.object(hardware, "CONFIG", Path(folder) / "hardware.json")
        )
        self.job = controller.Controller(motor.Motor())
        self.original = motor_schema.load()["hardware"]
        self.rig = self.original | {
            "values": self.original["values"] | {"lower_mm": 297, "upper_mm": 457}
        }
        self.flash = self.enterContext(patch.object(controller.rust_flash, "install"))
        self.build = self.enterContext(
            patch.object(controller, "build", return_value=b"image")
        )
        self.sim = self.enterContext(
            patch.object(
                controller.pendulum, "simulate", return_value=[{"lost": 0, "wins": 58}]
            )
        )
        self.thread = self.enterContext(patch.object(controller.threading, "Thread"))

    def finish(self):
        opts = self.thread.call_args.kwargs
        opts["target"](*opts["args"])

    def ready(self):
        saved = self.job.edit({**self.rig, "action": "save"})
        self.assertFalse(saved["matches"])
        self.finish()
        self.assertEqual(self.job.state["phase"], "ready")
        self.flash.assert_not_called()
        return {
            "action": "deploy",
            "version": saved["version"],
            "ticket": self.job.state["ticket"],
            "unloaded": True,
        }

    def test_save_generates_private_coefficients_then_verified_install(self):
        request = self.ready()
        source = self.build.call_args.args[1]
        self.assertIn("LOWER_UM: u32 = 297000", source)
        self.assertIn("UPPER_UM: u32 = 457000", source)
        self.assertNotEqual(
            source.split("COUPLING:")[1],
            balance_design.OUTPUT.read_text().split("COUPLING:")[1],
        )
        self.assertEqual(len(self.job.state["results"]), self.sim.call_count)
        self.job.request(request)
        with self.assertRaisesRegex(ValueError, "deployment"):
            self.job.motor.request({"action": "connect"})
        with self.assertRaisesRegex(ValueError, "busy"):
            self.job.request(request)
        self.finish()
        self.assertFalse(self.job.motor.deploying)
        schema = motor_schema.load()
        design = self.job.state["design"]
        self.flash.assert_called_once_with(prepared=(b"image", design))
        self.assertTrue(schema["hardware"]["matches"])
        for mode in ("learn", "balance"):
            self.assertEqual(schema["modes"][mode]["design"], design)
            self.assertEqual(schema["modes"][mode]["assembly"]["lower_mm"], 297)
        with self.assertRaises(ValueError):
            self.job.request(request)

    def test_prepare_uses_best_and_rejects_superseded_image(self):
        plans = Plans(motor_schema.BALANCE_PATH.read_bytes(), self.original)
        winner = Plan(
            2, (0.0,) * 12 + tuple(swing.REFERENCE.tolist()), swing.BALANCE_MS
        )
        original_ms = motor_schema.load()["modes"]["balance"]["fixed"]["duration"]
        plans.save(winner)
        version = self.original["version"]
        self.job.request({"action": "prepare", "version": version})
        self.finish()
        self.assertEqual(self.job.state["design"], plans.design(winner))
        self.assertIn(
            f"DESIGN: u32 = {plans.design(winner)};", self.build.call_args.args[1]
        )
        self.assertIn("SWING_MS: usize = 3400;", self.build.call_args.args[1])
        self.assertIn("RUN_MS: usize = 5400;", self.build.call_args.args[1])
        self.assertEqual(self.job.state["duration"], 5400)
        self.assertEqual(
            motor_schema.load()["modes"]["balance"]["fixed"]["duration"], original_ms
        )
        plans.save(Plan(7, tuple((swing.REFERENCE * 0.98).tolist())))
        with self.assertRaisesRegex(ValueError, "Saved swing changed"):
            self.job.request(
                {
                    "action": "deploy",
                    "version": version,
                    "ticket": self.job.state["ticket"],
                    "unloaded": True,
                }
            )
        self.flash.assert_not_called()
        hardware.record_board(self.original, plans.design(winner))
        self.assertEqual(
            motor_schema.load()["modes"]["balance"]["fixed"]["duration"], 5400
        )
        self.assertEqual(
            motor_schema.load()["modes"]["balance"]["design"], plans.design(winner)
        )

    def test_invalid_authorization_and_stale_inputs_never_flash(self):
        request = self.ready()
        for changed in ({"unloaded": False}, {"ticket": "old"}, {"version": "old"}):
            with self.assertRaises(ValueError):
                self.job.request(request | changed)
        with (
            patch.object(controller, "inputs", return_value=(None, None, "different")),
            self.assertRaisesRegex(ValueError, "changed"),
        ):
            self.job.request(request)
        hardware.edit(
            {**self.original, "action": "save", "version": request["version"]},
            motor_schema.load()["hardware"],
        )
        with self.assertRaisesRegex(ValueError, "changed"):
            self.job.request(request)
        self.flash.assert_not_called()

    def test_zero_settled_is_advisory_but_failed_install_still_blocks(self):
        self.sim.return_value = [{"lost": 256, "wins": 0}]
        self.job.request(self.ready())
        self.assertEqual(self.job.state["results"]["Matched"]["wins"], 0)
        self.flash.side_effect = ValueError("readback failed")
        with self.assertLogs(level="ERROR"):
            self.finish()
        self.assertIn("readback failed", self.job.state["message"])
        self.assertFalse(self.job.motor.deploying)
        self.assertFalse(motor_schema.load()["hardware"]["matches"])

    def test_interrupted_default_deployment_blocks_even_after_restart(self):
        saved = self.job.edit({**self.original, "action": "save"})
        # Nothing to build while the board already matches.
        self.thread.assert_not_called()
        self.job.request({"action": "prepare", "version": saved["version"]})
        self.finish()
        self.job.request(
            {
                "action": "deploy",
                "version": saved["version"],
                "ticket": self.job.state["ticket"],
                "unloaded": True,
            }
        )
        self.assertFalse(motor_schema.load()["hardware"]["matches"])
        self.finish()
        self.assertTrue(motor_schema.load()["hardware"]["matches"])

    def test_other_hardware_needs_no_firmware(self):
        version = self.original["version"]
        bare = self.job.edit({"action": "install", "id": "motor", "version": version})
        self.thread.assert_not_called()
        with self.assertRaisesRegex(ValueError, "own firmware"):
            self.job.request({"action": "prepare", "version": bare["version"]})

    def test_unsupported_hardware_and_replay_only_values(self):
        for change in ({"gear": 7}, {"bias_nm": 0.1}):
            with self.assertRaises(ValueError):
                controller.simulate(
                    motor_schema.BALANCE_PATH.read_bytes(),
                    self.rig["values"] | change,
                    self.job.progress,
                )
        self.sim.assert_not_called()
