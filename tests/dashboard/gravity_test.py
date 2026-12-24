"""Gravity estimation and continuous-hold snaps with simulated telemetry."""

import math
import random
import time
import unittest
from dataclasses import asdict, replace
from unittest.mock import Mock

from robot.dashboard import gravity, motor, motor_schema
from robot.dashboard.motor_motion import SnapCycle
from robot.rust_report import Sample
from tests.dashboard.rust_motor_test import IDLE, RUN

START = Sample.parse(IDLE)
GOAL = 10000
SWEEP = dict(RUN, goal=GOAL, travel=190000)


def turns(goal=GOAL, up=28, amplitude=42, observer_error=0, rotations=3):
    rng = random.Random(91)
    n = math.ceil((rotations + 0.2) * 3000000 / abs(goal)) + 25
    for k in range(n):
        angle = goal * 6 * k / 50
        x = math.radians(angle / 1000 - up)
        lag = math.radians(goal * 0.006 * 0.047 + observer_error)
        yield replace(
            START,
            tick=(START.tick + k * 400 + 2800) % 2**32,
            run=START.tick,
            position=int(math.fmod(angle, 360000)),
            speed=goal + round(rng.gauss(0, 150)),
            reference_mrpm=goal,
            state="drive",
            gate_off=False,
            ready=False,
            q=round(
                math.copysign(200, goal) - amplitude * math.sin(x) + rng.gauss(0, 6)
            ),
            disturbance_mrad_s2=round(
                -math.copysign(25000, goal)
                + amplitude * 145 * math.sin(x - lag)
                + rng.gauss(0, 90)
            ),
        )


class GravityTest(unittest.TestCase):
    def test_turn_count_drives_stop_progress_and_fit(self):
        for count in (1, 2, 4):
            source = motor_schema.source()
            source["gravity"]["sweep"].update(turns=count, pause_ms=1500, settle_ms=700)
            schema = motor_schema.compile_schema(source)
            sweep = gravity.Sweep(START.tick, SWEEP, 1500, schema)
            for sample in turns(rotations=count):
                if sweep.sample(sample):
                    break
            self.assertTrue(sweep.waiting, sweep.error)
            status = sweep.status(sample)
            self.assertEqual(status["target_turns"], count)
            self.assertEqual(
                status["progress"], round(sweep.progress / gravity.TURN, 2)
            )
            overrun = sweep.progress - count * gravity.TURN
            self.assertTrue(5000 <= overrun < 5000 + GOAL * 6 / 50)
            self.assertAlmostEqual(len(sweep.rows) / 50, 6 * count + 0.7, delta=0.15)
            idle = replace(START, run=START.tick, tick=sample.tick + 400, ready=True)
            sweep.sample(idle)
            self.assertEqual(sweep.result["turns"], count)
            self.assertEqual(sweep.result["spread"] is None, count == 1)
            self.assertFalse(sweep.ready(replace(idle, tick=idle.tick + 20000)))
            self.assertTrue(sweep.ready(replace(idle, tick=idle.tick + 30000)))

    def test_fit_thresholds_and_live_minimum(self):
        schema = motor_schema.load()
        rows = [gravity.row(s) for s in turns(rotations=2)]
        self.assertEqual(gravity.fit(rows, GOAL, schema)["turns"], 2)
        with self.assertRaisesRegex(ValueError, "3 complete"):
            gravity.fit(rows, GOAL, schema, complete=True)
        schema["gravity"]["fit"]["min_signal_ma"] = 100
        with self.assertRaisesRegex(ValueError, "Weak"):
            gravity.fit(rows, GOAL, schema)

    def test_one_turn_still_requires_observer_agreement(self):
        samples = list(turns(rotations=1))
        run = {
            "settings": SWEEP,
            "outcome": "Idle",
            "samples": [asdict(s) for s in samples],
        }
        result = gravity.history(run)
        self.assertAlmostEqual(result["Up from start · °"], 28, delta=2)
        self.assertEqual(result["Max phase deviation · °"], "N/A (one turn)")
        with self.assertRaisesRegex(ValueError, "LADRC"):
            gravity.fit(
                [gravity.row(s) for s in turns(rotations=1, observer_error=90)], GOAL
            )
        schema = motor_schema.load()
        schema["gravity"]["fit"]["minimum_turns"] = 2
        with self.assertRaisesRegex(ValueError, "2 complete"):
            gravity.history(run, schema)

    def test_two_turns_still_require_repeatability(self):
        first = list(turns(rotations=2, up=18))
        second = list(turns(rotations=2, up=38))
        samples = first[:325] + second[325:]
        with self.assertRaisesRegex(ValueError, "between turns"):
            gravity.fit([gravity.row(s) for s in samples], GOAL)

    def test_sign_phase_timing_and_wrap(self):
        for speed, up in [(15000, 359.9), (-7000, 185), (2000, 0)]:
            rows = [
                gravity.row(replace(s, tick=(s.tick - 120000) % 2**32))
                for s in turns(speed, up)
            ]
            result = gravity.fit(rows, speed)
            self.assertEqual(result["turns"], 3)
            self.assertLess(abs(gravity.wrap(result["up"] - up * 1000)), 1500)
            self.assertLess(abs(gravity.wrap((result["adrc_up"] - up) * 1000)), 300)
            self.assertAlmostEqual(result["iq_ma"], 42, delta=2)
            self.assertAlmostEqual(result["adrc"], 6.09, delta=0.1)

    def test_uncertain_and_inconsistent(self):
        data = list(turns())
        for samples in (
            data[:324],
            data[:110] + data[140:],
            turns(amplitude=0),
            turns(observer_error=180),
            [replace(s, constraints=1) for s in data],
            [replace(s, speed=-GOAL) for s in data],
            [replace(s, reference_mrpm=0) for s in data],
        ):
            with self.assertRaises(ValueError):
                gravity.fit([gravity.row(s) for s in samples], GOAL)

    def test_historical_fit_has_no_move(self):
        history = {
            "settings": SWEEP,
            "outcome": "Idle",
            "samples": [asdict(s) for s in turns()],
        }
        result = gravity.history(history)
        self.assertAlmostEqual(result["Up from start · °"], 28, delta=2)
        self.assertNotIn("move", result)

    def test_validate_both_legs_before_rotation(self):
        for speed, response in [(0, 500), (None, 500)]:
            with self.assertRaises(ValueError):
                gravity.Sweep(1, dict(SWEEP, response=response), speed)

    def command(self, m, action, **fields):
        m.request(
            dict(
                token="test",
                action=action,
                seq=m.seq + 1,
                tick=m.samples[-1].tick,
                stream=True,
                **fields,
            )
        )

    def report(self, m, s):
        m._supervise(s)
        m.samples.append(s)
        m.received = time.monotonic()

    def sweep(self, *, amplitude=42, **limits):
        m = motor.Motor(Mock())
        m._configure()
        self.addCleanup(m.close)
        m.port = Mock()
        m.port.write.side_effect = len
        m.token = "test"
        m.seq = 0
        m.samples.append(START)
        m.received = time.monotonic()
        self.command(
            m,
            "start",
            settings=dict(SWEEP, **limits),
            gravity="sweep",
            snap_speed=50000,
            snap_period=1000,
        )
        self.assertEqual(
            m.config["duration"], min(limits.get("duration", 120000), 120000)
        )
        for s in turns(amplitude=amplitude):
            m.echo = s.tick
            self.report(m, s)
            if m.sweep.waiting:
                break
        self.assertGreater(m.sweep.progress, 1080000)
        m.port.write.assert_called_with(b"STOP\n")
        self.assertFalse(m.sweep.result)
        idle = replace(
            START, run=START.tick, tick=s.tick + 800, position=340000, ready=0
        )
        self.report(m, idle)
        self.assertNotIn("move", m.sweep.status(idle))
        self.assertEqual(m.port.write.call_count, 2)
        return m

    def pause(self, m, steps=50, ready=True, position=5000):
        for i in range(steps):
            s = m.samples[-1]
            self.command(m, "keep", run=s.run)
            self.report(
                m,
                replace(
                    s,
                    tick=s.tick + 400,
                    position=position,
                    ready=int(ready and i == steps - 1),
                ),
            )
        # No USB keepalive or motion command during the pause.
        self.assertEqual(m.port.write.call_count, 2)
        return m.samples[-1]

    def test_upright_after_continuous_hold_uses_settled_angle(self):
        m = self.sweep()
        s = self.pause(m, 49)
        self.assertNotIn("move", m.sweep.status(s))
        s = self.pause(m, 1)
        move = m.sweep.status(s)["move"]
        self.assertAlmostEqual(move, 23000, delta=2000)
        self.command(m, "start", gravity="up", reference=START.tick)
        config = dict(SWEEP, mode=5, goal=move, speed=50000)
        m.port.write.assert_called_with(
            f"RUN RUST1 {s.tick} {motor.wire_settings(config, indexed=True)}\n".encode()
        )
        m.log.start.assert_called_with(
            s, config | {"snap_period": 1000, "tracking_mdeg": 2000}, m.schema
        )
        self.assertIsNone(m.sweep)
        self.command(m, "stop")
        m.port.write.assert_called_with(b"STOP\n")

    def test_settling_requires_continuous_gate_off_and_ready(self):
        m = self.sweep()
        s = self.pause(m, 55, ready=False)
        self.assertNotIn("move", m.sweep.status(s))
        self.report(m, replace(s, tick=s.tick + 400, state="offsets", gate_off=False))
        self.assertIsNone(m.run)
        self.assertIn("gates-off", m.sweep.error)

    def test_early_stop_never_arms_upright(self):
        sweep = gravity.Sweep(START.tick, SWEEP, 1500)
        for s in turns():
            sweep.sample(s)
            if sweep.progress > 900000:
                break
        sweep.sample(replace(s, state="stopping"))
        idle = replace(START, run=START.tick, tick=s.tick + 22000)
        sweep.sample(idle)
        self.assertFalse(sweep.waiting)
        self.assertNotIn("move", sweep.status(idle))
        with self.assertRaises(ValueError):
            sweep.upright(idle)

    def test_timer_budget_shared(self):
        m = self.sweep(duration=30000)
        s = self.pause(m)
        self.command(m, "start", gravity="up", reference=START.tick)
        self.assertEqual(m.config["duration"], 30000 - (s.tick - START.tick) // 20)

    def test_release_timeout_wrong_run_or_early_start_cannot_restart(self):
        for case in ("release", "timeout", "early", "wrong"):
            with self.subTest(case=case):
                m = self.sweep()
                s = self.pause(m, 49 if case == "early" else 50)
                port = m.port
                if case == "release":
                    self.command(m, "stop")
                if case == "timeout":
                    self.report(m, replace(s, tick=s.tick + 3200))
                with self.assertRaises(ValueError):
                    self.command(
                        m,
                        "start",
                        gravity="up",
                        reference=0 if case == "wrong" else START.tick,
                    )
                self.assertIsNone(m.sweep)
                self.assertEqual(
                    sum(
                        call.args[0].startswith(b"RUN")
                        for call in port.write.call_args_list
                    ),
                    1,
                )

    def test_refuse_weak_fit_excess_travel_timeout_and_moving_shaft(self):
        for limits, reason in [
            ({"amplitude": 2}, "Weak"),
            ({"travel": 100000}, "travel"),
            ({"duration": 19000}, "expired"),
            ({}, "settle"),
        ]:
            with self.subTest(reason=reason):
                m = self.sweep(**limits)
                s = self.pause(
                    m, 50 if limits else 250, ready=bool(limits), position=185000
                )
                self.assertIn(reason, m.sweep.error)
                self.assertNotIn("move", m.sweep.status(s))
                self.assertIsNone(m.run)

    def test_no_direct_indexed_start_or_sweep_without_clearance(self):
        for fields in (
            {"settings": dict(SWEEP, mode=5)},
            {
                "settings": SWEEP,
                "gravity": "sweep",
                "snap_speed": 15000,
                "snap_period": 1000,
            },
            {
                "settings": dict(SWEEP, travel=92000),
                "gravity": "sweep",
                "snap_speed": 50000,
                "snap_period": 1000,
            },
            {
                "settings": SWEEP,
                "gravity": "sweep",
                "snap_speed": 50000,
                "snap_period": 0,
            },
        ):
            m = motor.Motor()
            m._configure()
            port = m.port = Mock()
            m.token = "test"
            m.seq = 0
            m.samples.append(START)
            m.received = time.monotonic()
            with self.assertRaises(ValueError):
                self.command(m, "start", **fields)
            port.write.assert_not_called()

    def test_snap_advances_on_fresh_hold_at_fixed_deadlines(self):
        m = self.sweep()
        s = self.pause(m)
        self.command(m, "start", gravity="up", reference=START.tick)
        run = s.tick
        initial = m.config["goal"]
        for n in range(451):
            i, step = divmod(n, 50)
            at_deadline = n > 0 and step == 0
            previous = gravity.wrap(initial + 90000 * (i - int(at_deadline)))
            # A brief excursion just before the deadline never restarts a timer.
            s = replace(
                s,
                state="drive",
                tick=s.tick + 400,
                run=run,
                ready=0,
                gate_off=False,
                position=previous - (3500 if step == 49 else 900),
                speed=5520 if step == 49 else 1050,
            )
            self.report(m, s)
            if at_deadline:
                self.assertEqual(m.snaps.target, previous)
            self.command(m, "keep", run=run)
            expected = gravity.wrap(initial + 90000 * i)
            m.port.write.assert_called_with(
                f"INDEX {s.tick} {run} {expected}\n".encode()
            )
            self.assertEqual(m.live, {"angle": expected})
        self.command(m, "stop")
        self.command(m, "keep", run=run)
        m.port.write.assert_called_with(b"STOP\n")
        self.assertIsNone(m.snaps)

    def test_snap_tracking_error_stops_at_deadline_without_advancing(self):
        m = self.sweep()
        s = self.pause(m)
        self.command(m, "start", gravity="up", reference=START.tick)
        run = m.run
        for n in range(51):
            s = replace(
                s,
                state="drive",
                tick=s.tick + 400,
                run=run,
                ready=0,
                gate_off=False,
                position=m.config["goal"] - 2001,
            )
            self.report(m, s)
            self.command(m, "keep", run=run)
            if n < 50:
                self.assertEqual(m.run, run)
        self.assertIsNone(m.run)
        self.assertIsNone(m.snaps)
        self.assertIn("tracking error", m.notice)
        m.port.write.assert_called_with(b"STOP\n")

    def test_reverse_schedule_across_clock_wrap_and_late_holds(self):
        cycle = SnapCycle(-150000, -1, 750, 2)
        base = 2**32 - 2000
        self.assertIsNone(cycle.observe(replace(START, tick=base)))
        for i in range(8):
            target = gravity.wrap(-150000 - i * 90000)
            deadline = (base + (i + 1) * 15000) % 2**32
            self.assertIsNone(
                cycle.observe(replace(START, tick=deadline, position=target + 2000))
            )
            self.assertEqual(cycle.command((deadline - 1) % 2**32), target)
            # Stagger browser replies without shifting subsequent deadlines.
            stamp = (deadline + (i % 2) * 900) % 2**32
            self.assertEqual(cycle.command(stamp), gravity.wrap(target - 90000))
            self.assertEqual(cycle.command(stamp), cycle.target)
        missed = (base + 10 * 15000) % 2**32
        self.assertIn(
            "missed", cycle.observe(replace(START, tick=missed, position=cycle.target))
        )
        self.assertEqual(cycle.command(missed), -150000)
