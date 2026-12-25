"""End-to-end feedback and swing-up interlocks, without hardware."""

import unittest

import numpy as np

from robot.control import balance_design, pendulum, swing


class SwingTest(unittest.TestCase):
    def setUp(self):
        self.raw = pendulum.CONFIG.read_bytes()
        self.cfg, self.params = balance_design.assembly(self.raw)

    def test_hanging_capture_and_settling(self):
        table, cases, frames = balance_design.plan(self.raw)
        self.assertTrue(swing.accepted(cases["Matched"]))
        self.assertFalse(swing.accepted(cases["Stress"]))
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

    def test_stationary_plan_cannot_be_armed(self):
        table = swing.schedule(self.cfg, np.zeros_like(swing.REFERENCE))
        result = swing.validate(self.cfg, table, self.cfg["conditions"][0], 4)
        self.assertFalse(swing.accepted(result))
        self.assertLessEqual(result["stop"], swing.SWING_MS)
        self.assertIn(
            "pub const SWING_READY: bool = false;",
            swing.firmware(self.cfg, self.params, table, swing.accepted(result)),
        )
        self.assertFalse(swing.accepted({"nominal": True, "lost": 1, "wins": 3}))

    def test_no_shortcut_to_catch(self):
        self.cfg["simulation"]["duration_ms"] = swing.SWING_MS
        with self.assertRaisesRegex(ValueError, "settling"):
            swing.schedule(self.cfg, swing.REFERENCE)
