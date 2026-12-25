"""Causal estimates and paired offline diagnostics."""

import unittest
from unittest.mock import patch

import numpy as np

from robot.control import balance_design, pendulum, swing, swing_observer, swing_trials


class ObserverTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg, _ = balance_design.assembly(pendulum.CONFIG.read_bytes())

    def test_persistent_errors_learn_per_release_and_reset(self):
        gains = swing_observer.gains(self.cfg, swing.REFERENCE)
        fixed = swing_observer.gains(self.cfg, swing.REFERENCE, persistent=False)
        self.assertTrue(np.isfinite(gains).all())
        self.assertTrue((fixed[:, 4:] == 0).all())
        self.assertGreater(abs(gains[:, 4]).max(), 0)
        observer = swing_observer.Observer(self.cfg, gains)
        state = np.zeros((4, 2))
        zero = np.zeros(2)
        observer(1, state, zero, zero, zero)
        observer(250, state, zero, zero, np.array([0.001, 0.0]))
        self.assertNotEqual(observer.errors[0, 0], 0)
        self.assertTrue((observer.errors[:, 1] == 0).all())
        observer(1, state, zero, zero, zero)
        self.assertTrue((observer.errors == 0).all())

    def test_paired_results_preserve_baseline_and_independent_stream(self):
        with (
            patch.object(swing_trials, "SEARCH", 12),
            patch.object(swing_trials, "CHECK", 16),
        ):
            table = swing.schedule(self.cfg, swing.REFERENCE)
            for batch, n in ((None, 12), (7, 16)):
                baseline = swing.validate(self.cfg, table, batch=batch)
                scores, traces = swing_observer.compare(
                    self.cfg, swing.REFERENCE, batch=batch
                )
                self.assertEqual(scores["Adaptive"]["within"], n - baseline["lost"])
                self.assertEqual(scores["Adaptive"]["settled"], baseline["wins"])
                self.assertEqual(bool(traces), batch is None)
                for score in scores.values():
                    self.assertEqual(score["trials"], n)
                    self.assertLessEqual(score["within"], score["caught"])
                    misses = score["within"] - score["settled"]
                    self.assertLessEqual(score["final_speed_misses"], misses)
                    self.assertLessEqual(score["final_angle_misses"], misses)
                    self.assertGreaterEqual(
                        score["final_speed_misses"] + score["final_angle_misses"],
                        misses,
                    )

    def test_pretrip_uses_same_active_releases_and_first_trip(self):
        traces = {
            name: swing_observer.Trace(3, history=True)
            for name in ("Legacy", "Adaptive")
        }
        self.assertEqual(swing_observer.pretrip(traces), {})
        state = np.zeros((4, 3))
        for t in range(5, 216, 5):
            for name, trace in traces.items():
                est = state.copy()
                est[1] = np.deg2rad([t, 999, 999])
                est[3] = np.deg2rad([2, 999, 999])
                lost = np.array([t > 210, name == "Adaptive", t > 210])
                trace.record(
                    t,
                    state,
                    est,
                    lost,
                    np.full(3, t >= 210),
                    np.array([False, False, True]),
                )
        plots = swing_observer.pretrip(traces)
        self.assertEqual(traces["Legacy"].simultaneous, 1)
        for series in plots["angle"]["series"]:
            np.testing.assert_allclose(series["y"], np.arange(10, 211, 5))
        self.assertEqual(plots["speed"]["series"][0]["y"][-1], 2)

    def test_firmware_ramp_reference(self):
        table = swing.schedule(self.cfg, swing.REFERENCE)
        observer = swing_observer.Observer(self.cfg, None)
        state = np.zeros((4, 1))
        expected = {
            25: (0.068801, -0.061168),
            75: (0.097248, -0.454567),
            150: (0.135171, -0.903247),
        }
        for t in range(1, 151):
            i, r = divmod(t, swing.STRIDE)
            row = table[i] + (table[i + 1] - table[i]) * r / swing.STRIDE
            state = observer(
                t,
                state,
                np.array([-0.2]),
                np.array([-0.18]),
                np.array([-t * t * 0.000002]),
                row[9:],
            )
            if t in expected:
                demand = row[4] - row[5:9] @ (state[:, 0] - row[:4])
                np.testing.assert_allclose(
                    [state[1, 0], demand], expected[t], atol=1e-6
                )
        self.assertEqual(observer.errors[3, 0], 4)
