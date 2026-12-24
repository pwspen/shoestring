"""Numerical and recording checks for Observer Lab."""

import json
import unittest
from unittest.mock import Mock

import numpy as np

from robot.dashboard import observer as lab


class ObserverTest(unittest.TestCase):
    def test_signed_wire_and_units(self):
        words = [((-140000 << 9) | 141) % 2**32, (140000 << 9) | (-141 & 511)] * 500
        t = lab.decode({"words": words}, 149)
        self.assertEqual(t.angle.tolist(), [141, 0] * 500)
        self.assertEqual(t.current.tolist(), [-7, 7] * 500)
        self.assertIsNone(lab.quiet(t))
        with self.assertRaises(ValueError):
            lab.decode({"words": words[:500]}, 149)

    def test_forecast_includes_only_intervening_current(self):
        a = np.arange(20) * 0.01
        t = lab.Trace(np.zeros(20), a, 149)
        states = np.zeros((20, 1, 3))
        for i in range(1, 20):
            states[i, 0] = lab.F @ states[i - 1, 0] + lab.B * t.scale * a[i]
        t.angle = states[:, 0, 0].copy()
        for h in (1, 4, 10):
            np.testing.assert_allclose(lab.errors(t, states, h), 0, atol=1e-12)

    def test_eso_matches_firmware_offset_recurrence(self):
        t = lab.simulate(3)
        run = lab.replay(t, 0.4)
        kp, kv, ka = lab.eso_gains(np.array([10]))[0]
        offset = speed = disturbance = previous = 0.0
        for i, (angle, current) in enumerate(zip(t.angle, t.current, strict=True)):
            accel = disturbance + current * t.scale
            innovation = angle - previous - offset - speed - 0.5 * accel
            offset = (kp - 1) * innovation
            speed += accel + kv * innovation
            disturbance += ka * innovation
            previous = angle
        np.testing.assert_allclose(
            run.states[-1, 8], [previous + offset, speed, disturbance], atol=1e-10
        )
        np.testing.assert_allclose(
            run.covariance[-1, 9:18], run.covariance[-1, :9], atol=1e-8
        )
        self.assertTrue(np.all(lab.forecast(run, [1, 11, 22], 25) > 0))
        self.assertGreater(np.ptp(run.walks[:, -1]), 0)

    def test_paired_step_and_calibration(self):
        r = lab.demo()
        json.dumps(r, allow_nan=False)
        self.assertEqual(len(r["points"]), 49 + 3 * 9)
        self.assertEqual(r["points"][8]["delay"], 85)
        self.assertAlmostEqual(r["response"][-1][0], 50, places=2)
        self.assertTrue(r["learned"])
        self.assertEqual(r["quiet"], 200)
        self.assertTrue((np.diff(r["coverage"], axis=1) >= 0).all())

    def test_recorded_split_and_no_quiet_period(self):
        log = Mock()
        log.motion_traces.return_value = [
            {"id": k, "words": [1] * 1000} for k in ("a", "b")
        ]
        q = {"train": ["a"], "test": ["b"], "gain": ["149"]}
        with self.assertRaises(ValueError):
            lab.benchmark(log, dict(q, test=["a"]))
        with self.assertRaises(ValueError):
            lab.benchmark(log, dict(q, gain=["nan"]))
        result = lab.benchmark(log, q)
        self.assertFalse(result["learned"])
        self.assertIsNone(result["points"][8]["noise"])
        self.assertEqual(result["gain"], 149)
        json.dumps(result, allow_nan=False)

    def test_toml_controls_live_and_offline_covariance(self):
        from unittest.mock import patch

        from robot.dashboard import motor_experiment, motor_schema

        schema = motor_schema.load()
        schema["observers"].update(
            walk_ma=0.3, encoder_sigma_counts=0.7, initial_speed_counts_ms=0.2
        )
        schema["observer_search"].update(eso_max_hz=28, walk_candidates=4)
        motor_experiment.validate(schema)
        wire = motor_experiment.parameters(schema)
        self.assertEqual(
            [
                wire[k]
                for k in ("walk_ma", "encoder_sigma_counts", "initial_speed_counts_ms")
            ],
            [300, 700, 200],
        )
        with patch.object(motor_schema, "load", return_value=schema):
            self.assertEqual(lab.Tuning().hz[-1], 28)
            self.assertEqual(len(lab.Tuning().walks), 4)
        for payload in (
            {"kind": 2, "strength": 51, "id": 1},
            {"kind": True, "strength": 1, "id": 1},
            {"kind": 1, "strength": 1, "id": 0},
        ):
            with self.assertRaises(ValueError):
                motor_experiment.push(schema, {"sustained": 100}, payload)
        schema["observers"]["walk_ma"] = float("nan")
        with self.assertRaises(ValueError):
            motor_experiment.validate(schema)
