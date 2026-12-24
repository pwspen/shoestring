"""Verify passive motion scoring and uncertainty without a controller."""

import json
import math
import unittest
from dataclasses import replace

import numpy as np

from robot.dashboard import motor_model, motor_policy, motor_schema, motor_shadow
from tests.dashboard.motor_model_test import CONFIG, IDLE, trajectory


class ShadowTest(unittest.TestCase):
    def setUp(self):
        self.schema = motor_schema.load()

    def recorded(self, **limits):
        settings = dict(
            CONFIG, speed=60000, peak=900, sustained=600, q_voltage=5000, ramp=60000
        )
        settings.update(limits)
        model = motor_model.RodModel(self.schema, 50, 600, IDLE.tick, settings)
        rng = np.random.default_rng(11)
        for s in trajectory():
            q = round(s.q + rng.normal(0, 6))
            v = round(800 * s.speed * math.pi / 30000 + 0.9 * q)
            model.observe(replace(s, q=q, vq_mv=v))
        model.refresh()
        self.assertEqual(settings, model.settings)
        json.dumps(model.result, allow_nan=False)
        return model.result

    def test_block_covariance_matches_exhaustive_refits(self):
        rng = np.random.default_rng(7)
        x = rng.normal(size=(32, 6))
        ticks = np.r_[np.arange(16), np.arange(50, 66)]
        weights = rng.uniform(0.2, 1, len(x))
        y = rng.normal(size=len(x))

        def fit(w):
            return np.linalg.lstsq(x * np.sqrt(w[:, None]), y * np.sqrt(w), rcond=None)[
                0
            ]

        params = fit(weights)
        actual = motor_shadow.covariance(
            x, y - x @ params, weights, x.T @ (weights[:, None] * x), ticks, 5
        )
        changes = []
        for t in range(ticks[-1] + 5):
            keep = (ticks > t) | (ticks <= t - 5)
            changes.append(fit(weights * keep) - params)
        expected = np.array(changes).T @ np.array(changes) / 5
        np.testing.assert_allclose(actual, expected, atol=1e-13)

    def test_units_wrap_and_weak_gravity(self):
        params = np.array([10.0, 2, 60, -50, 0, 3])
        result = motor_shadow.uncertainty(params, np.eye(6), True, 12)
        np.testing.assert_allclose(
            np.diag(result["covariance"]), [100, 1, 1, 1, (180 / math.pi / 50) ** 2, 1]
        )
        params[3] = -1
        result = motor_shadow.uncertainty(params, np.eye(6), True, 12)
        self.assertIsNone(result["half95"][4])
        self.assertTrue(all(row[4] is None for row in result["covariance"]))

    def test_d_optimal_units_and_independent_excitation(self):
        eye = np.eye(6)
        self.assertAlmostEqual(motor_shadow.gain_bits(eye, eye), 3)
        self.assertLess(motor_shadow.gain_bits(eye, np.repeat(eye[:1], 6, axis=0)), 3)
        scale = np.diag([1000, 0.001, 1, 360, 12, 0.1])
        self.assertAlmostEqual(motor_shadow.gain_bits(scale.T @ scale, eye @ scale), 3)

    def test_ranked_output_and_approximate_intervals(self):
        result = self.recorded()
        matrix = np.array(result["covariance"])
        np.testing.assert_allclose(matrix, matrix.T, atol=1e-10)
        self.assertGreater(np.linalg.eigvalsh(matrix).min(), 0)
        self.assertTrue(all(x > 0 for x in result["half95"]))
        candidates = result["shadow"]["candidates"]
        self.assertEqual(len(candidates), 8)
        bits = [c["bits"] for c in candidates]
        self.assertEqual(bits, sorted(bits, reverse=True))
        for c in candidates:
            self.assertGreater(c["bits"], 0)
            self.assertLess(abs(c["span"]), 90)
            self.assertLessEqual(c["peak"], 600)
            self.assertLess(c["volts"], 5)
            self.assertEqual(c["slow"] + c["fast"], 4)

    def test_infeasible_candidates_do_not_suppress_fit(self):
        for settings, message in (
            ({"q_voltage": 100}, "voltage"),
            ({"sustained": 1}, "current"),
            ({"speed": 100}, "speed"),
            ({"duration": 500}, "timer"),
        ):
            result = self.recorded(**settings)
            self.assertIn("covariance", result)
            self.assertIn(message, result["shadow"]["reason"].lower())
            self.assertNotIn("candidates", result["shadow"])

    def test_validation(self):
        for key, value in (
            ("leg_ms", 10),
            ("correlation_ms", 0),
            ("max_span_deg", 361),
            ("variation", 1),
        ):
            schema = motor_schema.load()
            schema["identification"]["shadow"][key] = value
            with self.assertRaises(ValueError):
                motor_policy.validate_identification(schema)
