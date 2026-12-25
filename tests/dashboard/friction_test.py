"""Recover directional starts and drag from independent 1 kHz captures."""

import html
import re
import unittest
from pathlib import Path
from unittest.mock import Mock

import numpy as np

from robot.dashboard import (
    fit_models,
    friction,
    friction_trace,
    hardware,
    motor_formula,
    motor_schema,
    observer,
)
from robot.dashboard.motor_policy import TICKS_S
from tests.dashboard.setups import bare


def sweep(key, direction, schema, *, start_ma=185, extra=60, offset=0):
    """Shaft starts after a dwell, then sweeps through four speed bands."""
    run = {
        "id": key,
        "outcome": "Idle",
        "settings": {
            "mode": 1,
            "encoder_frame": "bench.0",
            "b0": 3800,
            "response": 200,
        },
        "hardware": hardware.snapshot(schema["hardware"]),
        "gaps": False,
        "gap_ticks": schema["telemetry"]["gap_ticks"],
    }
    setup = run["hardware"]
    values = setup["values"]
    inertia, _, _, gravity, _ = hardware.mechanics(setup["kind"], values)
    t = np.arange(3000) / 1000
    v = (
        direction
        * friction_trace.RPM
        * np.interp(
            t,
            [0, 0.4, 0.43, 0.8, 1.25, 1.9, 2.55, 2.8],
            [0, 0, 0.75, 0.8, 1.6, 3.5, 5.5, 0],
        )
    )
    angle = np.cumsum(v) / 1000
    accel = np.gradient(v, 0.001)
    x = angle + np.radians(offset)
    load = inertia * accel + gravity * np.sin(x) + values["bias_nm"]
    if setup["kind"] == hardware.PENDULUM:
        p = {
            k: spec[1]
            for k, spec in fit_models.parameters(setup["kind"], values).items()
        }
        load += fit_models.passive(x, v, accel, 0.001, p)
    rpm = v / friction_trace.RPM
    drag = (75 + 5 * abs(rpm) + extra * np.exp(-((rpm / 2) ** 2))) * np.tanh(
        v / values["transition_rad_s"]
    )
    # Hold current through the first few counts of movement.
    drag[350:410] = direction * start_ma
    ma = 1000 * load / values["nm_a"] + drag
    counts = np.diff(np.rint(angle / observer.RAD).astype(int), prepend=0)
    words = (
        (np.rint(ma * observer.WINDOW).astype(int) << 9) | (counts & 511)
    ) & 0xFFFFFFFF
    run["samples"] = [
        {
            "state": "drive",
            "tick": round(time * TICKS_S),
            "position": round(np.degrees(pos) * 1000),
            "shaft_mdeg": round((offset + np.degrees(pos)) * 1000),
            "link_mdeg": 0,
            "pose_marked": True,
            "origin": 0,
            "epoch": 0,
            "d": 0,
            "warnings": 0,
            "constraints": 0,
            "headroom_mv": 5000,
        }
        for time, pos in zip(t[::20], angle[::20], strict=True)
    ]
    item = {"id": key, "words": words.tolist(), "gain": 38}
    return run, item


def fixture(schema):
    pairs = [sweep(str(i), 1 if i % 2 else -1, schema) for i in range(6)]
    runs = {r["id"]: r for r, _ in pairs}
    log = Mock()
    log.motion_traces.side_effect = lambda ids: [
        item for _, item in pairs if item["id"] in ids
    ]
    log.read.side_effect = lambda k: {"runs": [runs[k]]}
    return log, runs


class FrictionTest(unittest.TestCase):
    def setUp(self):
        self.schema = bare()
        self.log, self.runs = fixture(self.schema)
        self.limits = self.schema["identification"]["mechanical"]

    def analyze(self, ids=None):
        return friction.analyze(self.log, ids or list(self.runs), self.schema)

    def test_identifies_breakaway_and_speed_curve(self):
        result = self.analyze()
        self.assertEqual(result["notes"], [])
        self.assertEqual(result["candidate"], "low")
        self.assertLess(result["scores"]["low"], result["scores"]["sliding"])
        self.assertLess(result["scores"]["low"], 5)
        np.testing.assert_allclose(result["coefficients"]["low"], [75, 5, 60], atol=6)
        for group in result["starts"]:
            self.assertEqual(group["count"], 3)
            self.assertAlmostEqual(group["median"], 185, delta=2)
            self.assertEqual(group["error"], 0)

    def test_link_reaction_and_gravity_removed(self):
        schema = motor_schema.load()
        run, item = sweep("p", 1, schema, offset=2)
        s = friction_trace.extract(run, item, self.limits)
        self.assertGreater(len(s.speed), 20)
        expected = friction.features(
            s.speed, run["hardware"]["values"]["transition_rad_s"]
        ) @ [75, 5, 60]
        self.assertLess(np.median(abs(s.drag - expected)), 4)

    def test_onset_dither_brief_release_and_bad_reports(self):
        counts = np.zeros(200)
        amps = np.full(200, 0.18)
        clean = np.ones(200, dtype=bool)
        counts[:50:2] = 1
        counts[55:60] = 7
        self.assertIsNone(friction_trace.breakaway(counts, amps, clean, 0))
        counts[55:] = np.arange(145)
        self.assertAlmostEqual(
            friction_trace.breakaway(counts, amps, clean, 0.02)["ma"], 160
        )
        self.runs["0"]["samples"][20]["d"] = self.limits["max_d_ma"] + 1
        result = self.analyze()
        self.assertIsNone(result["runs"][0]["onset"])
        self.assertEqual(result["runs"][0]["excluded"], 1)
        self.assertTrue(result["notes"])

    def test_missing_coverage(self):
        result = self.analyze(["1", "3", "5"])
        self.assertNotIn("candidate", result)
        self.assertTrue(result["notes"])
        result = self.analyze(["1", "2"])
        self.assertNotIn("scores", result)
        self.assertTrue(result["notes"])

    def test_example_sweep_can_be_resolved_in_both_directions(self):
        page = Path(friction.__file__).with_name("motor-history.html").read_text()
        formula = html.unescape(re.search(r"<code>(.*?)</code>", page)[1])
        for sign in ("", "-"):
            rpm = motor_formula.evaluate(sign + formula, 3000)
            self.assertAlmostEqual(max(abs(rpm)), 5.5)
            counts = np.rint(
                np.cumsum(rpm) * friction_trace.RPM * friction_trace.DT / observer.RAD
            )
            self.assertLess(
                np.degrees(abs(counts[-1]) * observer.RAD), friction_trace.ARC_DEG
            )
            direction = -1 if sign else 1
            onset = friction_trace.breakaway(
                counts, np.full(len(rpm), direction * 0.15), np.ones(len(rpm), bool), 0
            )
            self.assertEqual(onset["direction"], direction)

    def test_missing_trace_and_unsettled_link(self):
        schema = motor_schema.load()
        run, item = sweep("p", 1, schema)
        run["samples"][0]["link_mdeg"] = 12000
        with self.assertRaisesRegex(ValueError, "upper link"):
            friction_trace.extract(run, item, self.limits)
        self.log.motion_traces.side_effect = None
        self.log.motion_traces.return_value = []
        with self.assertRaisesRegex(ValueError, "motion trace"):
            self.analyze()

    def test_held_out_run_cannot_predict_itself(self):
        signals = []
        for i in range(6):
            d = 1 if i % 2 else -1
            v = np.array([0.7, 1.4, 3, 6]) * d
            drag = friction.features(v, 0.1) @ [80, 2, 0]
            if i == 0:
                drag += 100
            signals.append(friction_trace.Sweep(str(i), 0, True, 0, None, v, drag))
        result = friction.report(
            signals, {"transition_rad_s": 0.1, "nm_a": 1, "drag_nm": 0.1}
        )
        self.assertAlmostEqual(result["runs"][0]["errors"]["sliding"], 100)
        self.assertEqual(result["candidate"], "sliding")

    def test_rejects_unmatched_and_incomplete_runs(self):
        for bad in ({"outcome": "Recording"}, {"gaps": True}, {"hardware": None}):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                run = self.runs["0"] | bad
                friction_trace.extract(
                    run, self.log.motion_traces(["0"])[0], self.limits
                )
        with self.assertRaises(ValueError):
            self.analyze(["0", "0"])
        self.runs["1"]["settings"]["encoder_frame"] = "other.0"
        with self.assertRaisesRegex(ValueError, "encoder session"):
            self.analyze()
