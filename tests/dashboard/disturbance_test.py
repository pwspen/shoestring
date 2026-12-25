"""The disturbance parts against a simulated pendulum and firmware observer."""

import math
import unittest
from dataclasses import replace

import numpy as np
from scipy.integrate import solve_ivp

from robot.dashboard import disturbance, hardware, motor_schema
from robot.dashboard.mechanism import Mechanism, replay
from robot.rust_report import Sample
from tests.dashboard.mechanism_test import COUNTS
from tests.dashboard.rust_motor_test import DRIVE
from tests.dashboard.setups import bare

DT = 0.001
OBSERVER = 10  # unit: Hz
DRIVE = Sample.parse(DRIVE)
T = np.arange(0, 5, DT)


def shaft(t):
    """Angle, speed and acceleration of the driven link, from rest."""
    return (
        0.9 * (1 - np.cos(2 * t)) + 0.05 * (1 - np.cos(15 * t)),
        1.8 * np.sin(2 * t) + 0.75 * np.sin(15 * t),
        3.6 * np.cos(2 * t) + 11.25 * np.cos(15 * t),
    )


def simulate(setup, b0):
    """Current that produces this motion, and what LADRC makes of the two."""
    v = setup["values"]
    a, b, d, g, h = hardware.mechanics(setup["kind"], v)
    x, speed, accel = shaft(T)
    reaction = np.zeros_like(T)
    if d:
        damping = Mechanism(setup).damping

        def swing(t, state):
            (angle, rate), (at, moving, change) = state, shaft(t)
            bend = at - angle
            pull = b * (math.sin(bend) * moving**2 - math.cos(bend) * change)
            slow = damping * (moving - rate)
            return rate, (pull - h * math.sin(angle) + slow) / d

        link, rate = solve_ivp(swing, (0, 5), [0, 0], t_eval=T, rtol=1e-9, atol=1e-10).y
        turn = np.array([swing(t, s)[1] for t, s in zip(T, zip(link, rate))])
        reaction = b * (np.cos(x - link) * turn + np.sin(x - link) * rate**2)
    drag = v["drag_nm"] * np.tanh(speed / v["transition_rad_s"])
    torque = a * accel + reaction + g * np.sin(x) + drag + v["bias_nm"]
    amps = torque / v["nm_a"]
    # motion.rs, one step per millisecond.
    p = math.exp(-math.tau * OBSERVER * DT)
    gains = 1 - p**3, 1.5 * (1 - p) ** 2 * (1 + p) / DT, (1 - p) ** 3 / DT**2
    offset, estimate, found = 0.0, speed[0], np.zeros_like(T)
    for i in range(1, len(T)):
        change = found[i - 1] + b0 * (amps[i - 1] + amps[i]) / 2
        miss = x[i] - x[i - 1] - offset - DT * (estimate + 0.5 * DT * change)
        offset = (gains[0] - 1) * miss
        estimate += DT * change + gains[1] * miss
        found[i] = found[i - 1] + gains[2] * miss
    return x, speed, amps, found


def split(setup, b0):
    """Totals of the parts at 50 Hz beside the simulated estimate, in rad/s²."""
    x, speed, amps, found = simulate(setup, b0)
    model = Mechanism(setup)
    config = {"mode": 1, "b0": round(b0 * 100), "observer": OBSERVER}
    model.split = disturbance.split(setup, config)
    parts = []
    for i in range(0, len(T), 20):
        sample = replace(
            DRIVE,
            tick=i * 20,
            rotor=round(-x[i] / math.tau * COUNTS) % 16384,
            speed=round(speed[i] / math.tau * 60_000),
            q=round(amps[i] * 1000),
        )
        parts.append(model.update(sample)["parts"])
    return parts, found[::20]


class DisturbanceTest(unittest.TestCase):
    def check(self, setup, b0, names):
        parts, want = split(setup, b0)
        self.assertEqual(set(parts[-1]), names)
        total = np.array([sum(p.values()) for p in parts]) / 1000
        error = total - want
        self.assertGreater(np.std(want), 2)
        # Quantized current and 20 ms between reports leave a little.
        self.assertLess(np.std(error), 0.05 * np.std(want))
        self.assertLess(abs(np.mean(error)), 0.02 * np.std(want))
        return parts

    def test_pendulum_parts_add_up_to_the_firmware_estimate(self):
        setup = hardware.snapshot(motor_schema.load()["hardware"])
        gain = hardware.gain(setup["kind"], setup["values"])
        self.check(setup, gain, {"gravity", "link", "friction"})

    def test_a_wrong_gain_and_bias_show_as_motor_mismatch(self):
        setup = hardware.snapshot(motor_schema.load()["hardware"])
        gain = hardware.gain(setup["kind"], setup["values"])
        setup["values"] = setup["values"] | {"bias_nm": 0.05}
        parts = self.check(setup, 1.3 * gain, {"gravity", "link", "friction", "motor"})
        self.assertGreater(max(abs(p["motor"]) for p in parts), 1000)

    def test_a_bare_motor_has_only_friction(self):
        setup = hardware.snapshot(bare()["hardware"])
        gain = hardware.gain(setup["kind"], setup["values"])
        self.check(setup, gain, {"friction"})

    def test_only_modes_with_the_observer_are_split(self):
        setup = hardware.snapshot(bare()["hardware"])
        config = {"mode": 1, "b0": 100, "observer": 10}
        self.assertIsNotNone(disturbance.split(setup, config))
        for change in ({"mode": 0}, {"mode": 3}, {"mode": 8}, {"experiment": 1}):
            self.assertIsNone(disturbance.split(setup, config | change))
        self.assertIsNone(disturbance.split(None, config))

    def test_recorded_runs_are_split_on_opening(self):
        setup = hardware.snapshot(bare()["hardware"])
        rows = [
            vars(replace(DRIVE, tick=400 * i, rotor=0, speed=0)).copy()
            for i in range(3)
        ]
        for row in rows:
            del row["parts"]
        settings = {"mode": 1, "b0": 100, "observer": 10}
        replay({"hardware": setup, "settings": settings, "samples": rows})
        self.assertEqual(set(rows[-1]["parts"]), {"friction", "motor"})
