"""Recover a displaced gravity axis independently of friction and current bias."""

import math
import unittest
from unittest.mock import Mock

import numpy as np
from scipy.integrate import solve_ivp

from robot.dashboard import (
    fit_data,
    fit_models,
    fitting,
    hardware,
    motor_schema,
    recording,
)
from robot.dashboard.motor_policy import TICKS_MS, TICKS_S
from robot.firmware_limits import OUTPUT_COUNTS
from robot.rust_report import Sample
from tests.dashboard.rust_motor_test import IDLE
from tests.dashboard.setups import bare


def swing(t, origin=0, frequency=0.12, bias=0.034, down=37):
    """Angle since the start, speed and the current that this motion takes."""
    w = 2 * math.pi * frequency
    x = 1.35 * (1 - np.cos(w * t))
    v = 1.35 * w * np.sin(w * t)
    a = 1.35 * w * w * np.cos(w * t)
    current = (
        0.06 * a
        + 0.5 * np.sin(x + math.radians(origin - down))
        + 0.08 * np.tanh(v / 0.1)
        + 0.025 * v
        + bias
    )
    return x, v, current


def recorded(origin=0, *args, turns=3):
    """The 1 kHz records of an arc, taken `turns` after power-up."""
    records = np.zeros(18000, recording.layout())
    t = np.arange(len(records)) / 1000
    x, _, current = swing(t, origin, *args)
    records["tick"] = np.arange(len(t)) * TICKS_MS
    start = (turns + origin / 360) * OUTPUT_COUNTS
    records["counts"] = np.round(start + x * OUTPUT_COUNTS / math.tau)
    records["q"] = current
    records["headroom"] = 0.5
    return records


def arc(key, origin=0, frequency=0.12, frame="first.0", bias=0.034, down=37):
    hz = 50
    t = np.arange(hz * 18) / hz
    x, v, current = swing(t, origin, frequency, bias, down)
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
            "speed": round(math.degrees(rate) / 6 * 1000),
            "vq_mv": round(1000 * (rate / 1.5 + 0.6 * i)),
            "epoch": 0,
            "origin": round(origin * OUTPUT_COUNTS / 360),
        }
        for ti, angle, rate, i in zip(t, x, v, current, strict=True)
    ]
    return {
        "id": key,
        "hardware": hardware.snapshot(motor_schema.load()["hardware"]),
        "settings": {"mode": 2, "encoder_frame": frame, "goal": 155000},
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
        self.records = {}
        self.log.records.side_effect = self.records.get
        self.data = {
            "train": ["slow"],
            "test": ["fast"],
            "version": self.schema["hardware"]["version"],
            "models": ["rigid"],
        }

    def analyze(self, **kwargs):
        return self.report(**kwargs)["results"]

    def report(self, **kwargs):
        return fitting.analyze(self.log, self.schema, self.data | kwargs)

    def down(self, result, index=0):
        return result["zeros"][index]["down"]

    def test_known_offset_fixed_drag_and_independent_validation(self):
        params = {"drag_nm": {"method": "fixed", "value": 0.08}}
        (result,) = self.analyze(parameters=params)
        self.assertAlmostEqual(self.down(result), 37, delta=0.4)
        self.assertTrue(result["zeros"][0]["resolved"])
        self.assertAlmostEqual(result["values"]["bias_nm"], 0.034, delta=0.004)
        self.assertEqual(result["values"]["drag_nm"], 0.08)
        self.assertLess(result["test"], 10)
        self.assertGreater(result["before"], result["test"])
        self.assertTrue(result["points"])
        self.assertIn("gravity_nm", result["adopt"])
        # A rigid load lumps the free link into its inertia.
        self.assertNotIn("inertia", result["adopt"])
        self.runs["fast"] = arc("fast", 50, 0.2, bias=0.12)
        (changed,) = self.analyze(parameters=params)
        self.assertEqual(changed["values"], result["values"])
        self.assertGreater(changed["test"], 70)

    def test_records_replace_the_reports_of_the_same_motion(self):
        (reports,) = self.analyze()
        self.records["slow"] = recorded()
        self.records["fast"] = recorded(50, 0.2)
        for run in self.runs.values():
            for s in run["samples"]:
                # Three turns since power-up. Reports no longer matter otherwise.
                s["origin"] += 3 * OUTPUT_COUNTS
                s |= {"position": 0, "q": 0}
        (result,) = self.analyze()
        self.assertAlmostEqual(self.down(result), self.down(reports), delta=0.2)
        for name in ("gravity_nm", "inertia", "drag_nm", "viscous", "bias_nm"):
            self.assertAlmostEqual(
                result["values"][name], reports["values"][name], delta=0.004
            )
        self.assertLess(result["test"], 10)

    def test_a_bad_millisecond_costs_only_its_surroundings(self):
        clean = fit_data.motion(self.runs["slow"], self.schema, recorded())
        for change in ("flags", "headroom", "gap"):
            with self.subTest(change):
                records = recorded()
                if change == "gap":
                    records = np.delete(records, 9000)
                else:
                    records[change][9000] = 2 if change == "flags" else 0
                m = fit_data.motion(self.runs["slow"], self.schema, records)
                lost = np.flatnonzero(clean.use & ~m.use) * m.dt
                self.assertLess(abs(lost - 9).max(), 0.3)
                self.assertGreater(len(lost), 2)
                self.assertEqual(bool(m.notes), change == "gap")

    def test_fits_use_the_recorded_hardware_and_never_mix_it(self):
        motor = hardware.snapshot(bare()["hardware"])
        self.runs["fast"]["hardware"] = motor
        with self.assertRaisesRegex(ValueError, "different loads"):
            self.analyze()
        self.runs["slow"]["hardware"] = motor
        with self.assertRaisesRegex(ValueError, "Reload the parameters"):
            self.analyze()
        with self.assertRaisesRegex(ValueError, "valid models"):
            self.analyze(version=motor["version"], models=["links"])
        options = fitting.options(self.schema, self.runs["slow"])
        self.assertEqual(list(options["models"]), ["rigid"])
        self.assertNotIn("coupling", options["parameters"])
        self.assertFalse(options["installed"])
        self.assertTrue(fitting.options(self.schema)["installed"])

    def test_retired_modes_are_not_fitted(self):
        self.runs["slow"]["settings"]["mode"] = 7
        with self.assertRaisesRegex(ValueError, "retired"):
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

    def test_sessions_are_combined_with_a_zero_each(self):
        self.runs["fast"] = arc("fast", 50, 0.2, "second.0", down=-120)
        self.runs["old"] = arc("old", 0, 0.16, None, down=171)
        (result,) = self.analyze(train=["slow", "fast", "old"], test=[])
        self.assertEqual(
            [z["frame"] for z in result["zeros"]], ["first.0", "second.0", "old"]
        )
        for index, want in enumerate((37, -120, 171)):
            self.assertAlmostEqual(self.down(result, index), want, delta=0.5)
        self.assertAlmostEqual(result["values"]["gravity_nm"], 0.5, delta=0.01)
        # Every run is predicted by the others, apart from its own zero.
        self.assertEqual([r["key"] for r in result["runs"]], ["slow", "fast", "old"])
        self.assertTrue(all(r["own_zero"] and r["rms"] < 15 for r in result["runs"]))
        with self.assertRaisesRegex(ValueError, "own zero"):
            self.analyze(
                train=["slow", "fast"],
                test=[],
                parameters={"down_deg": {"method": "fixed", "value": 37}},
            )

    def test_bad_reports_cost_their_surroundings_and_not_the_run(self):
        clean = fit_data.motion(self.runs["slow"], self.schema)
        rows = self.runs["slow"]["samples"]
        rows[300]["constraints"] = 2
        rows[500]["headroom_mv"] = 0
        # High d current leaves torque alone, and old warnings say nothing.
        rows[400] |= {"d": 900, "warnings": 64}
        del rows[600:606]
        m = fit_data.motion(self.runs["slow"] | {"gaps": True}, self.schema)
        self.assertFalse(m.use[300] or m.use[500] or m.use[603])
        self.assertTrue(m.use[400])
        # Nine samples of smoothing each side of two reports and one gap.
        self.assertEqual(clean.use.sum() - m.use.sum(), 19 + 19 + 26)
        self.assertTrue(m.notes)
        (result,) = self.analyze()
        self.assertAlmostEqual(self.down(result), 37, delta=0.6)

    def test_resting_samples_are_left_out(self):
        rows = self.runs["slow"]["samples"]
        for i in range(100):
            rows.append(rows[-1] | {"tick": rows[-1]["tick"] + 400, "q": 700})
        m = fit_data.motion(self.runs["slow"], self.schema)
        self.assertFalse(m.use[-90:].any())

    def test_unusable_run_is_reported_and_the_rest_fitted(self):
        self.runs["short"] = arc("short")
        del self.runs["short"]["samples"][20:]
        report = self.report(train=["slow", "short"])
        self.assertEqual([s["key"] for s in report["skipped"]], ["short"])
        self.assertAlmostEqual(self.down(report["results"][0]), 37, delta=0.5)
        for key, value in (("epoch", 1), ("origin", 3)):
            self.runs["fast"] = arc("fast")
            self.runs["fast"]["samples"][1][key] = value
            with self.assertRaisesRegex(ValueError, "No usable validation"):
                self.analyze()

    def test_estimates_may_change_between_runs_of_one_load(self):
        old = self.runs["fast"]["hardware"]
        old["values"] = old["values"] | {"nm_a": 1.4, "drag_nm": 0.3}
        old["version"] = "before"
        report = self.report(train=["fast", "slow"], test=[])
        # Today's estimates apply when the same load is still installed.
        self.assertEqual(report["version"], self.schema["hardware"]["version"])
        self.assertTrue(fitting.options(self.schema, self.runs["fast"])["installed"])

    def test_voltage_contradicts_the_torque_constant(self):
        report = self.report()
        self.assertAlmostEqual(report["back_emf"]["nm_a"], 1, delta=0.03)
        self.assertFalse(any("Voltage" in w for w in report["results"][0]["warnings"]))
        fixed = {"nm_a": {"method": "fixed", "value": 1.5}}
        (result,) = self.analyze(parameters=fixed)
        self.assertTrue(any("Voltage" in w for w in result["warnings"]))

    def test_low_speed_drag_is_optional(self):
        (plain,) = self.analyze()
        self.assertEqual(plain["values"]["low_speed_nm"], 0)
        for run in self.runs.values():
            for row in run["samples"]:
                v = row["speed"] * math.pi / 30000
                extra = (
                    0.06 * math.exp(-((v / (math.tau / 30)) ** 2)) * math.tanh(v / 0.1)
                )
                row["q"] += round(1000 * extra)
        (result,) = self.analyze(parameters={"low_speed_nm": {"method": "fit"}})
        self.assertAlmostEqual(result["values"]["low_speed_nm"], 0.06, delta=0.02)
        self.assertIn("low_speed_nm", result["adopt"])

    def test_link_reaction_and_gravity_with_fixed_mechanics(self):
        m = fit_data.motion(self.runs["slow"], self.schema)
        config = fit_models.parameters(self.schema["hardware"])
        p = {key: v[1] for key, v in config.items()}
        p.update(down_deg=25, hinge_damping_nm_s=0.003, drag_nm=0.07, bias_nm=0.032)
        # Reference integration uses upper generalized momentum as its state,
        # independently of the fit's acceleration recurrence.
        b, d, h, c = (p[k] for k in hardware.LINKS)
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
        fixed = {k: v for k, v in p.items() if k not in free}
        result, _ = fitting.evaluate(
            "links",
            "pendulum",
            [m],
            [],
            (fixed, free, {}),
            p,
            self.schema["identification"]["fit"],
            math.inf,
        )
        self.assertAlmostEqual(self.down(result), 25, delta=0.1)
        self.assertLess(result["test"], 2)
        self.assertIn("drag_nm", result["adopt"])


class EncoderReference(unittest.TestCase):
    def test_epoch_cannot_be_negative(self):
        self.assertEqual(Sample.parse(IDLE.strip() + b" REF 0 0").epoch, 0)
        with self.assertRaises(ValueError):
            Sample.parse(IDLE.strip() + b" REF -1 0")
