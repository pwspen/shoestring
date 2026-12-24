"""Synthetic, no USB or saved bench data."""

import json
import unittest

import numpy as np

from robot.dashboard import motor_schema
from robot.dashboard.motor_fit import electrical, mechanical


def probe(kp=0.55, ki=1150):
    """Stationary RL plant with one-cycle delay and 100 µs feedback filter."""
    x = filtered = previous = integral = v = 0.0
    words = []
    random = np.random.default_rng(1234)
    for r in np.tile(np.repeat([80, 180, -80, -180], 128), 8):
        q = x + random.normal(0, 0.006)
        filtered += (q - filtered) / 3
        error = r / 1000 - filtered
        integral += ki * 0.000025 * (previous + error)
        previous = error
        new = kp * error + integral
        words.append((round(q * 1000) & 4095) | ((round(new * 1000) & 4095) << 12))
        x += (v - 0.35 * x) / 0.000225 * 0.00005
        v = new
    return words


def motion(sign):
    samples = []
    for n in range(400):
        t = 0.02 * n
        speed = sign * (1.6 + 0.9 * np.sin(4 * t))
        alpha = sign * 3.6 * np.cos(4 * t)
        i = 0.007 * alpha + 0.14 * sign + 0.025 * speed + 0.01
        v = speed / 1.5 + 0.35 * i + 0.09 * np.sign(i)
        samples.append(
            {
                "tick": (2**32 - 5000 + n * 400) % 2**32,
                "state": "drive",
                "speed": round(speed * 30000 / np.pi),
                "q": round(1000 * i),
                "vq_mv": round(1000 * v),
                "d": 7,
                "headroom_mv": 400,
            }
        )
    return {
        "poll_hz": 50,
        "gap_ticks": 600,
        "settings": {"mode": 3},
        "samples": samples,
        "outcome": "Idle",
    }


class FitTest(unittest.TestCase):
    def test_estimates_and_retest(self):
        result = electrical(probe())
        json.dumps(result, allow_nan=False)
        self.assertAlmostEqual(result["R effective · Ω"], 0.35, delta=0.02)
        self.assertAlmostEqual(result["Lq effective · µH"], 225, delta=20)
        self.assertNotEqual(result["Iq −3 dB bracket · Hz"], "Unresolved")
        trial = electrical(
            probe(
                result["Trial current_p · 250 Hz"], result["Trial current_i · 250 Hz"]
            )
        )
        self.assertLess(trial["Overshoot · %"], result["Overshoot · %"])

    def test_configured_trial_and_motion_analysis(self):
        schema = motor_schema.load()
        schema["identification"]["electrical"]["trial_hz"] = 200
        self.assertIn("Trial current_p · 200 Hz", electrical(probe(), schema))
        runs = [motion(1), motion(-1)]
        runs[0].update(poll_hz=25, gap_ticks=1200, samples=runs[0]["samples"][::2])
        self.assertIn("Installed inertia · kg m²", mechanical(runs, schema))
        schema["identification"]["mechanical"]["min_headroom_mv"] = 500
        with self.assertRaisesRegex(ValueError, "headroom"):
            mechanical(runs, schema)

    def test_bad_traces(self):
        words = probe()
        for data in [words[:80], [0] * 4096]:
            with self.assertRaises(ValueError):
                electrical(data)
        # A moving rotor or a voltage rail is reported, not refused.
        moved = electrical(words[:-1] + [20 << 24])
        self.assertGreaterEqual(moved["Rotor travel · counts"], 20)
        railed = electrical(words[:-1] + [1000 << 12])
        self.assertGreaterEqual(railed["Peak q voltage · mV"], 1000)

    def test_loaded_inertia_and_friction(self):
        result = mechanical([motion(1), motion(-1)])
        json.dumps(result, allow_nan=False)
        self.assertAlmostEqual(result["Ideal output Kt · Nm/A"], 1, delta=0.01)
        self.assertAlmostEqual(result["Installed inertia · kg m²"], 0.007, delta=0.0001)
        self.assertAlmostEqual(result["Sliding friction · Nm"], 0.14, delta=0.005)
        self.assertAlmostEqual(
            result["Viscous friction · Nm s/rad"], 0.025, delta=0.002
        )
        self.assertAlmostEqual(result["Acceleration · rad/s²/A"], 143, delta=2)

    def test_report_ambiguous(self):
        # One direction cannot separate friction from bias. The fit says so
        # through its condition number instead of refusing.
        one = mechanical([motion(1)])
        both = mechanical([motion(1), motion(-1)])
        self.assertGreater(one["Motion condition"], 100 * both["Motion condition"])
        blocked = motion(-1)
        for row in blocked["samples"]:
            row["headroom_mv"] = 0
        self.assertEqual(
            mechanical([motion(1), blocked])["Usable windows"], one["Usable windows"]
        )

    def test_acceleration_gain_does_not_require_torque_constant(self):
        runs = [motion(1), motion(-1)]
        for run in runs:
            for sample in run["samples"]:
                sample["vq_mv"] = 0
        result = mechanical(runs)
        self.assertNotIn("Ideal output Kt · Nm/A", result)
        self.assertNotIn("Installed inertia · kg m²", result)
        self.assertAlmostEqual(result["Acceleration · rad/s²/A"], 143, delta=2)
