"""Synthetic, no USB or saved bench data."""

import json
import unittest

import numpy as np

from robot.dashboard import motor_schema
from robot.dashboard.motor_fit import back_emf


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
    def test_torque_constant_from_voltage(self):
        schema = motor_schema.load()
        runs = [motion(1), motion(-1)]
        runs[0].update(poll_hz=25, gap_ticks=1200, samples=runs[0]["samples"][::2])
        result = back_emf(runs, schema)
        json.dumps(result, allow_nan=False)
        self.assertAlmostEqual(result["nm_a"], 1, delta=0.01)
        self.assertAlmostEqual(result["resistance"], 0.35, delta=0.02)
        for row in (row for run in runs for row in run["samples"]):
            row["headroom_mv"] = 0
        self.assertIsNone(back_emf(runs, schema))
