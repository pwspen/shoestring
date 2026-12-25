"""Starts from rest, corrected with whatever the joint fit found."""

import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np

from robot.dashboard import breakaway, motor_schema, observer
from robot.dashboard.motor_policy import TICKS_MS

TERMS = {"gravity_nm": 0.5, "bias_nm": 0.02, "nm_a": 1.0, "down_deg": 10.0}


def capture(key, direction, ma):
    """400 ms at rest under current, then steady motion."""
    counts = np.r_[np.zeros(400), np.ones(1100)].astype(int) * direction
    amps = np.where(np.arange(1500) < 410, ma, 80 * direction)
    words = ((amps * observer.WINDOW) << 9 | (counts & 511)) & 0xFFFFFFFF
    row = {"state": "drive", "constraints": 0, "headroom_mv": 500}
    run = {
        "id": key,
        "gap_ticks": 30 * TICKS_MS,
        "samples": [row | {"tick": t * TICKS_MS} for t in range(0, 1500, 20)],
    }
    return run, {"id": key, "words": words.tolist(), "gain": 1}


class BreakawayTest(unittest.TestCase):
    def setUp(self):
        self.limits = motor_schema.load()["identification"]["mechanical"]

    def test_fitted_load_is_removed_from_each_start(self):
        # Held 30° past down, so gravity takes 250 mA and the bias 20.
        pairs = [
            capture(f"{d}{i}", d, 270 + d * 150) for d in (1, -1) for i in range(3)
        ]
        log = Mock()
        log.motion_traces.return_value = [item for _, item in pairs]
        runs = [run for run, _ in pairs]
        found = breakaway.starts(log, runs, self.limits)
        self.assertEqual(len(found), 6)
        motions = [SimpleNamespace(key=r["id"], start=np.radians(40)) for r in runs]
        result = breakaway.report(found, motions, lambda m: TERMS)
        for side in ("forward", "reverse"):
            self.assertEqual(result[side]["count"], 3)
            self.assertAlmostEqual(result[side]["median"], 150, delta=1)
            self.assertAlmostEqual(result[side]["error"], 0)
        self.assertEqual(result["notes"], [])
        few = breakaway.report(found, motions[:2], lambda m: TERMS)
        self.assertEqual(few["reverse"], {"count": 0})
        self.assertTrue(few["notes"])

    def test_limiting_and_gaps_hide_a_start(self):
        for change in ({"constraints": 1}, {"headroom_mv": 0}, None):
            run, item = capture("a", 1, 150)
            if change:
                run["samples"][20] |= change
            else:
                del run["samples"][19:21]
            log = Mock()
            log.motion_traces.return_value = [item]
            self.assertEqual(breakaway.starts(log, [run], self.limits), {})

    def test_onset_ignores_dither_and_brief_release(self):
        counts = np.zeros(200)
        amps = np.full(200, 0.18)
        clean = np.ones(200, dtype=bool)
        counts[:50:2] = 1
        counts[55:60] = 7
        self.assertIsNone(breakaway.onset(counts, amps, clean))
        counts[55:] = np.arange(145)
        self.assertAlmostEqual(breakaway.onset(counts, amps, clean)["ma"], 180)
