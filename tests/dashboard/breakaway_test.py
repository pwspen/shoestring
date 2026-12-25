"""Starts from rest, corrected with whatever the joint fit found."""

import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np

from robot.dashboard import breakaway, motor_schema, recording
from robot.dashboard.motor_policy import TICKS_MS

TERMS = {"gravity_nm": 0.5, "bias_nm": 0.02, "nm_a": 1.0, "down_deg": 10.0}


def capture(direction, ma):
    """400 ms at rest under current, then steady motion."""
    records = np.zeros(1500, recording.layout())
    records["tick"] = np.arange(1500) * TICKS_MS
    records["counts"] = 70_000 + np.r_[np.zeros(400), np.arange(1, 1101)] * direction
    records["q"] = np.where(np.arange(1500) < 410, ma, 80 * direction) / 1000
    records["headroom"] = 0.5
    return records


def starts(captures, limits):
    log = Mock()
    log.records.side_effect = captures.get
    return breakaway.starts(log, [{"id": key} for key in captures], limits)


class BreakawayTest(unittest.TestCase):
    def setUp(self):
        self.limits = motor_schema.load()["identification"]["mechanical"]

    def test_fitted_load_is_removed_from_each_start(self):
        # Held 30° past down, so gravity takes 250 mA and the bias 20.
        captures = {
            f"{d}{i}": capture(d, 270 + d * 150) for d in (1, -1) for i in range(3)
        }
        # Runs from before the stream have no records.
        found = starts(captures | {"old": None}, self.limits)
        self.assertEqual(len(found), 6)
        motions = [SimpleNamespace(key=k, start=np.radians(40)) for k in captures]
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
        for column, value in (("flags", 1), ("headroom", 0), ("tick", 0)):
            with self.subTest(column):
                records = capture(1, 150)
                self.assertTrue(starts({"a": records}, self.limits))
                records[column][380] = value
                self.assertEqual(starts({"a": records}, self.limits), {})

    def test_onset_ignores_dither_and_brief_release(self):
        counts = np.zeros(200)
        amps = np.full(200, 0.18)
        clean = np.ones(200, dtype=bool)
        counts[:50:2] = 1
        counts[55:60] = 7
        self.assertIsNone(breakaway.onset(counts, amps, clean))
        counts[55:] = np.arange(145)
        self.assertAlmostEqual(breakaway.onset(counts, amps, clean)["ma"], 180)
