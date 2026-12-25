"""Recover a displaced gravity axis independently of friction and current bias."""

import math
import unittest
from unittest.mock import Mock

import numpy as np
from scipy.integrate import solve_ivp

from robot.dashboard import fit_data, fit_models, fitting, hardware, motor_schema
from robot.dashboard.motor_policy import TICKS_S
from robot.firmware_limits import OUTPUT_COUNTS
from robot.rust_report import Sample
from tests.dashboard.pendulum_fit_test import synthetic
from tests.dashboard.rust_motor_test import IDLE
from tests.dashboard.setups import bare


def arc(key, origin=0, frequency=0.12, frame="first.0", bias=0.034):
    hz = 50
    t = np.arange(hz * 18) / hz
    w = 2 * math.pi * frequency
    x = 1.35 * (1 - np.cos(w * t))
    v = 1.35 * w * np.sin(w * t)
    a = 1.35 * w * w * np.cos(w * t)
    current = (
        0.06 * a
        + 0.5 * np.sin(x + math.radians(origin - 37))
        + 0.08 * np.tanh(v / 0.1)
        + 0.025 * v
        + bias
    )
    samples = [
        {
            "state": "drive",
            "tick": round(ti * TICKS_S),
            "position": round(math.degrees(angle) * 1000),
            "q": round(i * 1000),
            "warnings": 0,
            "constraints": 0,
            "d": 0,
            "headroom_mv": 500,
            "epoch": 0,
            "origin": round(origin * OUTPUT_COUNTS / 360),
        }
        for ti, angle, i in zip(t, x, current, strict=True)
    ]
    return {
        "id": key,
        "hardware": hardware.snapshot(motor_schema.load()["hardware"]),
        "settings": {"mode": 6, "encoder_frame": frame, "goal": 155000},
        "outcome": "Idle",
        "samples": samples,
        "poll_hz": hz,
        "gap_ticks": 600,
        "gaps": False,
    }


class Fits(unittest.TestCase):
    def setUp(self):
        self.schema = motor_schema.load()
        self.runs = {"slow": arc("slow"), "fast": arc("fast", 50, 0.2)}
        self.log = Mock()
        self.log.read.side_effect = lambda key: {"runs": [self.runs[key]]}
        self.data = {
            "train": ["slow"],
            "test": ["fast"],
            "version": self.schema["hardware"]["version"],
            "models": ["rigid"],
        }

    def analyze(self, **kwargs):
        return fitting.analyze(self.log, self.schema, self.data | kwargs)["results"]

    def test_known_offset_fixed_drag_and_independent_validation(self):
        params = {"drag_nm": {"method": "fixed", "value": 0.08}}
        (result,) = self.analyze(parameters=params)
        self.assertAlmostEqual(result["values"]["down_deg"], 37, delta=0.4)
        self.assertAlmostEqual(result["values"]["bias_nm"], 0.034, delta=0.004)
        self.assertEqual(result["values"]["drag_nm"], 0.08)
        self.assertLess(result["test"], 10)
        self.assertIn("down_deg", result["stderr"])
        self.assertTrue(result["points"])
        self.runs["fast"] = arc("fast", 50, 0.2, bias=0.12)
        (changed,) = self.analyze(parameters=params)
        self.assertEqual(changed["values"], result["values"])
        self.assertGreater(changed["test"], 70)

    def test_fits_use_the_recorded_hardware_and_never_mix_it(self):
        motor = hardware.snapshot(bare()["hardware"])
        self.runs["fast"]["hardware"] = motor
        with self.assertRaisesRegex(ValueError, "same hardware"):
            self.analyze()
        self.runs["slow"]["hardware"] = motor
        with self.assertRaisesRegex(ValueError, "Reload the parameters"):
            self.analyze()
        with self.assertRaisesRegex(ValueError, "valid models"):
            self.analyze(version=motor["version"], models=["nonlinear"])
        options = fitting.options(self.schema, self.runs["slow"])
        self.assertEqual(list(options["models"]), ["rigid"])
        self.assertNotIn("coupling", options["parameters"])
        self.assertFalse(options["installed"])
        self.assertTrue(fitting.options(self.schema)["installed"])
        del self.runs["slow"]["hardware"]
        with self.assertRaisesRegex(ValueError, "Assign the hardware"):
            self.analyze()

    def test_grid_selects_on_training_and_bounds_are_checked(self):
        sweep = {"method": "sweep", "low": 27, "high": 47, "steps": 3}
        (result,) = self.analyze(parameters={"down_deg": sweep})
        self.assertEqual(len(result["cases"]), 3)
        self.assertEqual(result["values"]["down_deg"], 37)
        for bad in (
            sweep | {"steps": 1000},
            sweep | {"high": 1},
            {"method": "fit", "value": float("nan")},
        ):
            with self.assertRaises(ValueError):
                self.analyze(parameters={"down_deg": bad})

    def test_frames_gaps_saturation_and_mixed_epochs(self):
        for bad in [
            arc("fast", frame="reconnect.0"),
            arc("fast", frame=None),
            arc("fast") | {"gaps": True},
        ]:
            self.runs["fast"] = bad
            with self.assertRaises(ValueError):
                self.analyze()
        for key, value in [("epoch", 1), ("warnings", 64), ("origin", 3)]:
            self.runs["fast"] = arc("fast")
            self.runs["fast"]["samples"][1][key] = value
            with self.assertRaises(ValueError):
                self.analyze()

    def test_old_learn_trace_and_unresolved_direction(self):
        self.runs["old"] = {
            "id": "old",
            "settings": {
                "mode": 8,
                "duration": 4000,
                "balance_design": self.schema["hardware"]["default_design"],
            },
            "outcome": "Time limit",
            "samples": [],
            "trace": synthetic(),
        }
        results = self.analyze(
            train=["old"], test=[], models=["linear", "nonlinear"], version=None
        )
        self.assertTrue(any("bias" in s for s in results[0]["warnings"]))
        for item in results:
            self.assertTrue(item["warnings"])
            self.assertFalse(item["adopt"])

    def test_nonlinear_reaction_and_gravity_with_fixed_mechanics(self):
        m = fit_data.motion(
            self.runs["slow"], self.schema, validation=False, split=True
        )
        config = fit_models.parameters("pendulum", self.schema["hardware"]["values"])
        p = {key: v[1] for key, v in config.items()}
        p.update(down_deg=25, hinge_damping_nm_s=0.003, drag_nm=0.07, bias_nm=0.032)
        # Reference integration uses upper generalized momentum as its state,
        # independently of the fit's acceleration recurrence.
        b, d, h, c = (p[k] for k in fit_models.LINKS)
        t = np.arange(len(m.x)) * m.dt
        omega = 0.7

        def lower(time):
            return (
                1.35 * (1 - np.cos(time * omega)) - math.radians(25),
                1.35 * omega * np.sin(time * omega),
                1.35 * omega**2 * np.cos(time * omega),
            )

        def rhs(time, state):
            angle, momentum = state
            x, v, _ = lower(time)
            rate = (momentum - b * np.cos(x - angle) * v) / d
            return rate, b * np.sin(x - angle) * v * rate - h * np.sin(angle) + c * (
                v - rate
            )

        states = solve_ivp(rhs, (0, t[-1]), [0, 0], t_eval=t, rtol=1e-8, atol=1e-10).y
        y = states[0]
        w, _ = rhs(t, states)
        x, m.v, m.accel = lower(t)
        m.x = x + math.radians(25)
        momentum = p["inertia"] * m.v + b * np.cos(x - y) * w
        m.current = (
            np.gradient(momentum, m.dt)
            + b * np.sin(x - y) * m.v * w
            + p["gravity_nm"] * np.sin(x)
            + c * (m.v - w)
            + p["drag_nm"] * np.tanh(m.v / p["transition_rad_s"])
            + p["bias_nm"]
        ) / p["nm_a"]
        free = {
            "down_deg": (0, -180, 180),
            "drag_nm": (0.1, 0, 0.5),
            "bias_nm": (0, -0.2, 0.2),
        }
        result = fitting.evaluate(
            "nonlinear",
            [m],
            {k: v for k, v in p.items() if k not in free},
            free,
            {},
            self.schema["gravity"]["fit"],
            math.inf,
        )
        self.assertAlmostEqual(result["values"]["down_deg"], 25, delta=0.1)
        self.assertLess(result["test"], 2)
        self.assertIn("drag_nm", result["adopt"])


class EncoderReference(unittest.TestCase):
    def test_epoch_cannot_be_negative(self):
        self.assertEqual(Sample.parse(IDLE.strip() + b" REF 0 0").epoch, 0)
        with self.assertRaises(ValueError):
            Sample.parse(IDLE.strip() + b" REF -1 0")
