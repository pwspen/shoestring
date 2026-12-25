"""End-to-end feedback and swing-up simulation, without hardware."""

import unittest
from unittest.mock import patch

import numpy as np

from robot.control import balance_design, pendulum, pendulum_rig, swing


class SwingTest(unittest.TestCase):
    def setUp(self):
        self.raw = pendulum.CONFIG.read_bytes()
        self.cfg, self.params = balance_design.assembly(self.raw)

    def test_hanging_capture_and_settling(self):
        table, cases, frames = balance_design.plan(self.raw)
        self.assertEqual(cases["Matched"]["lost"], 0)
        self.assertGreater(cases["Matched"]["wins"], 0)
        self.assertGreater(cases["Stress"]["lost"], 0)
        self.assertEqual(frames[0], [0.0] * 5)
        self.assertEqual(
            (len(frames) - 1) * swing.STRIDE, self.cfg["simulation"]["duration_ms"]
        )
        self.assertTrue(np.isfinite(table).all())
        trace = np.array(frames)
        self.assertLessEqual(
            abs(trace[:, 4]).max(), self.cfg["motor"]["current_limit_a"]
        )
        self.assertLess(cases["Matched"]["rpm"], self.cfg["motor"]["speed_limit_rpm"])
        self.assertLess(trace[:, 0].min(), 0)
        self.assertTrue(np.allclose(trace[-1, :2], np.pi, atol=0.01))
        self.assertTrue(np.allclose(trace[-1, 2:4], 0, atol=0.05))

    def test_missed_catch_is_reported_without_a_firmware_gate(self):
        table = swing.schedule(self.cfg, np.zeros_like(swing.REFERENCE))
        result = swing.validate(self.cfg, table, self.cfg["conditions"][0], 4)
        self.assertEqual(result["lost"], 4)
        self.assertEqual(result["wins"], 0)
        self.assertLessEqual(result["stop"], swing.SWING_MS)
        source = swing.firmware(self.cfg, self.params, table)
        self.assertNotIn("SWING_READY", "\n".join(source))
        self.assertTrue(any("pub static PATH" in line for line in source))

    def test_no_shortcut_to_catch(self):
        self.cfg["simulation"]["duration_ms"] = swing.SWING_MS
        with self.assertRaisesRegex(ValueError, "settling"):
            swing.schedule(self.cfg, swing.REFERENCE)

    def test_firmware_ceiling_overrides_planner_and_explains_stop(self):
        table = swing.schedule(self.cfg, swing.REFERENCE)
        limits = swing.firmware_limits.load()
        configured = self.cfg["motor"]["speed_limit_rpm"]
        slower = limits["motion"] | {"speed_trip_mrpm": 10000}
        with patch.object(
            swing.firmware_limits, "load", return_value=limits | {"motion": slower}
        ):
            self.assertEqual(swing.speed_limit(self.cfg), 10)
            result = swing.validate(self.cfg, table, self.cfg["conditions"][0], 4)
            self.assertEqual(result["lost"], 4)
            self.assertLess(result["stop"], swing.SWING_MS)
            self.assertIn("10 rpm", result["reason"])
            self.cfg["motor"]["speed_limit_rpm"] = 5
            self.assertEqual(swing.speed_limit(self.cfg), 5)
        self.assertGreater(configured, 10)

    def test_exposure_stop_is_reported(self):
        table = swing.schedule(self.cfg, swing.REFERENCE)
        self.cfg["assembly"]["sustained_ma"] = 1
        with patch.object(swing, "exposure_budget", return_value=1):
            result = swing.validate(self.cfg, table, self.cfg["conditions"][0], 4)
        self.assertIn("exposure", result["reason"])

    def test_gentle_search_on_measured_links_hands_off_without_a_turn(self):
        values = pendulum_rig.physical(self.cfg) | {
            "lower_mm": 401.6,
            "upper_mm": 332.0,
            "joint_g": 52.0,
            "lower_overhang_mm": 11.1,
            "upper_length_mm": 484.4,
            "lower_mass_g": 126.0,
            "upper_mass_g": 133.5,
            "nm_a": 1.34,
            "drag_nm": 0.12451,
            "transition_rad_s": 0.029065,
        }
        cfg, _ = balance_design.assembly(self.raw, values)
        cfg["motor"].update(speed_limit_rpm=120, current_limit_a=5)
        cfg["assembly"].update(sustained_ma=3000, current_limit_a=5)
        cfg["regulator"].update(angle_deg=10, velocity_deg_s=100, current_a=0.5)
        cfg["simulation"]["fall_deg"] = 90
        knots = swing.search(cfg, seed=2)
        path = swing.rollout(cfg, knots[None], 1)[:, :, 0]
        self.assertLessEqual(np.max(np.abs(knots)), 1)
        np.testing.assert_allclose(path[-1, :2], np.pi, atol=np.deg2rad(5))
        table = swing.schedule(cfg, knots)
        result = swing.validate(cfg, table, cfg["conditions"][0], 4)
        self.assertIsNone(result["stop"])
        self.assertLess(result["rpm"], swing.speed_limit(cfg))

    def test_longest_swing_uses_compact_schedule_and_full_balance_window(self):
        cfg = swing.timed(self.cfg, 5000)
        self.assertEqual(cfg["simulation"]["duration_ms"], 7000)
        self.assertEqual(swing.catch_time(self.cfg), swing.SWING_MS)
        for ms in [0, 2201, 5100]:
            with self.assertRaises(ValueError):
                swing.timed(self.cfg, ms)
        knots = np.pad(swing.REFERENCE, (28, 0))
        table = swing.schedule(cfg, knots)
        stride = swing.schedule_stride(cfg)
        self.assertEqual((len(table) - 1) * stride, 7000)
        result = swing.validate(cfg, table, cfg["conditions"][0], 4)
        self.assertIsNone(result["stop"])
        self.assertEqual((len(result["frames"]) - 1) * swing.STRIDE, 7000)
        source = "\n".join(swing.firmware(cfg, self.params, table))
        self.assertIn("SWING_MS: usize = 5000;", source)
        self.assertIn("RUN_MS: usize = 7000;", source)
        self.assertIn("PATH: [[i16; 13]; 201]", source)
        self.assertIn("HOLD_OBSERVER: [[i16; 4]; 81]", source)
        with self.assertRaises(ValueError):
            balance_design.plan(self.raw, None, tuple(knots.tolist()))

    def test_timing_changes_id_even_when_currents_are_unchanged(self):
        knots = tuple(swing.REFERENCE.tolist())
        self.assertNotEqual(
            balance_design.identity(self.raw, None, knots),
            balance_design.identity(self.raw, None, knots, swing.BALANCE_MS),
        )
