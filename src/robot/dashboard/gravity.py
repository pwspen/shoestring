"""Identify a vertical-plane eccentric load from constant-speed XDrive runs."""

import math

import numpy as np

from robot.dashboard import motor_schema
from robot.dashboard.motor_motion import TURN, wrap
from robot.dashboard.motor_policy import TICKS_MS
from robot.xdrive import require

# Low-frequency group delay of the sampled 10 Hz triple-pole observer,
# including the half-sample acceleration term. See motion::observe.
LAG = (0.5 + 3 / math.expm1(2 * math.pi * 10 / 1000)) / 1000


def harmonic(angle, signal):
    """Fit c + A sin(theta - up), with A positive and angles in radians."""
    x = np.column_stack((np.ones_like(angle), np.sin(angle), np.cos(angle)))
    coef = np.linalg.lstsq(x, signal, rcond=None)[0]
    _, sine, cosine = coef
    amplitude = math.hypot(sine, cosine)
    phase = math.degrees(math.atan2(-cosine, sine)) % 360
    residual = np.mean((signal - x @ coef) ** 2)
    return phase, amplitude, float(1 - residual / max(np.var(signal), 1e-12))


def fit(rows, goal, schema=None, *, complete=False):
    """Compare the gravity component of -Iq and the signed LADRC disturbance."""
    gravity = (schema or motor_schema.load())["gravity"]
    sweep, limits = gravity["sweep"], gravity["fit"]
    minimum = sweep["turns"] if complete else limits["minimum_turns"]
    require(
        goal and len(rows) >= limits["min_samples"], "Too few samples for gravity fit."
    )
    data = np.array(rows, dtype=float)
    tick, angle, speed, ramp, current, disturbance, flags = data.T
    # Skip the initial ramp and settling. Never interpolate across a dropout.
    steady = np.flatnonzero(abs(ramp - goal) <= sweep["ramp_tolerance_mrpm"])
    require(len(steady) > 0, "The velocity ramp never settled.")
    elapsed = (tick - tick[steady[0]]) % 2**32
    index = np.flatnonzero(
        (elapsed >= sweep["settle_ms"] * TICKS_MS) & (elapsed < 2**31)
    )
    require(len(index) >= limits["min_samples"], "Too little steady motion.")
    tick, angle, speed, ramp, current, disturbance, flags = data[index].T
    distance = np.unwrap(np.deg2rad(angle / 1000)) * np.sign(goal)
    distance = (distance - distance[0]) / (2 * np.pi)
    turns = min(sweep["turns"], int(distance[-1]))
    require(turns >= minimum, f"Need at least {minimum} complete turns after settling.")
    use = (distance >= 0) & (distance < turns)
    require(
        np.all(np.diff(tick[use]) % 2**32 <= limits["max_gap_ms"] * TICKS_MS),
        "Telemetry gap during rotation.",
    )
    require(
        np.all(speed[use] * goal > 0)
        and np.std(speed[use] - goal) < limits["max_speed_std_fraction"] * abs(goal)
        and abs(np.mean(speed[use]) - goal)
        < limits["max_speed_bias_fraction"] * abs(goal),
        "Speed varied too much. Check for sticking or saturation.",
    )
    require(
        np.mean((flags[use].astype(int) & (1 | 2 | 8)) != 0)
        < limits["max_limited_fraction"],
        "Current, voltage or heat limiting during rotation.",
    )
    # Equal angular weighting keeps slow parts of the turn from dominating.
    # At steady speed the motor counters gravity. The observer reports the
    # opposite sign and lags by roughly 47 ms.
    size = limits["angle_bins"]
    laps = []
    for lap in range(turns):
        segment = (distance >= lap) & (distance < lap + 1)
        bins = (angle[segment] % TURN * size // TURN).astype(int)
        count = np.bincount(bins, minlength=size)
        require(np.all(count > 0), "Incomplete angle coverage.")
        theta = np.deg2rad(angle[segment] / 1000)
        values = np.column_stack(
            (
                np.sin(theta),
                np.cos(theta),
                -current[segment],
                disturbance[segment] / 1000,
            )
        )
        laps.append(
            np.array(
                [np.bincount(bins, weights=v, minlength=size) / count for v in values.T]
            )
        )
    sine, cosine, iq, observer = np.mean(laps, axis=0)
    angle = np.arctan2(sine, cosine)
    up, amps, quality = harmonic(angle, iq)
    obs_up, accel, obs_quality = harmonic(
        angle - goal * math.pi / 30000 * LAG, observer
    )
    agreement = abs(wrap((obs_up - up) * 1000)) / 1000
    require(
        amps >= limits["min_signal_ma"]
        and min(quality, obs_quality) >= limits["min_r2"]
        and accel > 0,
        "Weak or non-sinusoidal gravity signal.",
    )
    require(
        agreement <= limits["max_observer_error_deg"],
        "Gravity phase disagrees with LADRC.",
    )
    spread = None
    if turns > 1:
        phases = [harmonic(np.arctan2(s, c), i)[0] for s, c, i, _ in laps]
        deviation = max(abs(wrap((p - up) * 1000)) / 1000 for p in phases)
        require(
            deviation <= limits["max_turn_deviation_deg"],
            "Inconsistent gravity phase between turns.",
        )
        spread = round(deviation, 2)
    return {
        "up": round(up * 1000) % TURN,
        "iq_ma": round(amps, 2),
        "adrc": round(accel, 3),
        "adrc_up": round(obs_up, 2) % 360,
        "spread": spread,
        "r2": round(quality, 3),
        "observer_r2": round(obs_quality, 3),
        "turns": turns,
    }


def row(s):
    return (
        s.tick,
        s.position,
        s.speed,
        s.reference_mrpm,
        s.q,
        s.disturbance_mrad_s2,
        s.constraints,
    )


def history(run, schema=None):
    require(
        run["settings"]["mode"] == 1 and run["outcome"] == "Idle",
        "Choose a completed velocity run.",
    )
    rows = [
        (
            s["tick"],
            s["position"],
            s["speed"],
            s["reference_mrpm"],
            s["q"],
            s["disturbance_mrad_s2"],
            s["constraints"],
        )
        for s in run["samples"]
        if s["state"] == "drive"
    ]
    result = fit(rows, run["settings"]["goal"], schema)
    return {
        "Up from start · °": result["up"] / 1000,
        "Gravity Iq amplitude · mA": result["iq_ma"],
        "LADRC amplitude · rad/s²": result["adrc"],
        "LADRC up, lag corrected · °": result["adrc_up"],
        "Turns": result["turns"],
        "Max phase deviation · °": result["spread"]
        if result["spread"] is not None
        else "N/A (one turn)",
        "Iq R²": result["r2"],
        "LADRC R²": result["observer_r2"],
    }


class Sweep:
    """One continuous hold. Only a planned stop may lead to a position run."""

    def __init__(self, run, config, up_speed, schema=None):
        schema = schema or motor_schema.load()
        self.schema = schema
        self.policy = schema["gravity"]["sweep"]
        self.turns = self.policy["turns"]
        self.timeout_ms = self.policy["timeout_ms"]
        self.max_rows = (
            math.ceil(self.timeout_ms * schema["telemetry"]["poll_hz"] / 1000) + 1
        )
        self.goal = config["goal"]
        motor_schema.check_run(schema, config, "gravity")
        motor_schema.check(schema, "snap_speed", up_speed, config, "gravity")
        self.position = dict(config, mode=5, speed=up_speed)
        self.run = run
        self.rows = []
        self.steady = None
        self.sampling = False
        self.progress = 0
        self.total = 0
        self.result = {}
        self.error = ""
        self.waiting = False
        self.idle_tick = None

    def remaining(self, tick):
        # A user timer covers both phases, including coast-down. Never restart it.
        return self.position["duration"] - (tick - self.run) % 2**32 // TICKS_MS

    def sample(self, s):
        if self.error:
            return False
        if s.run != self.run or s.state == "fault":
            self.error = "Sweep reference lost."
            return False
        if self.waiting:
            self.prepare_restart(s)
            return False
        if s.state in ("stopping", "idle"):
            self.error = f"Sweep stopped before {self.turns} steady turns."
        if s.state != "drive":
            return False
        step = wrap(s.position - self.rows[-1][1]) if self.rows else 0
        self.total += abs(step)
        self.rows.append(row(s))
        policy = self.policy
        if (
            self.steady is None
            and abs(s.reference_mrpm - self.goal) <= policy["ramp_tolerance_mrpm"]
        ):
            self.steady = s.tick
        if (
            self.steady is not None
            and (s.tick - self.steady) % 2**32 >= policy["settle_ms"] * TICKS_MS
        ):
            # Match the fit's origin at the first settled sample.
            if self.sampling:
                self.progress += step * (1 if self.goal > 0 else -1)
            self.sampling = True
        if (
            self.total >= (self.turns + policy["extra_turns"]) * TURN
            or len(self.rows) >= self.max_rows
        ):
            self.error = f"Sweep stopped before {self.turns} steady turns."
        elif self.progress >= self.turns * TURN + policy["overrun_deg"] * 1000:
            self.waiting = True
        return self.waiting or bool(self.error)

    def prepare_restart(self, s):
        if self.position["duration"] and self.remaining(s.tick) < 100:
            self.error = "Drive time expired before the upright move."
        elif s.state == "idle" and s.gate_off:
            if self.idle_tick is None:
                self.idle_tick = s.tick
                try:
                    self.result = fit(self.rows, self.goal, self.schema, complete=True)
                except ValueError as exc:
                    self.error = str(exc)
                self.rows.clear()
            elif (s.tick - self.idle_tick) % 2**32 >= self.policy[
                "restart_timeout_ms"
            ] * TICKS_MS:
                self.error = f"Upright move did not start within {self.policy['restart_timeout_ms'] / 1000:g} seconds."
            if self.ready(s) and abs(self.move(s)) >= self.position["travel"]:
                self.error = f"Upright move of {self.move(s) / 1000:.2f}° exceeds the travel stop."
        elif self.idle_tick is not None:
            self.error = "Lost gates-off confirmation."

    def ready(self, s):
        return (
            self.waiting
            and not self.error
            and self.idle_tick is not None
            and (s.tick - self.idle_tick) % 2**32
            < self.policy["restart_timeout_ms"] * TICKS_MS
            and s.run == self.run
            and s.state == "idle"
            and s.gate_off
            and s.ready
        )

    def move(self, s):
        return wrap(self.result["up"] - s.position)

    def upright(self, s):
        require(self.ready(s), "Wait for gates-off confirmation.")
        duration = self.remaining(s.tick) if self.position["duration"] else 0
        return dict(self.position, goal=self.move(s), duration=duration)

    def status(self, s):
        response = dict(
            run=self.run,
            target_turns=self.turns,
            progress=round(self.progress / TURN, 2),
            error=self.error,
            waiting=self.waiting and not self.error,
            **self.result,
        )
        if self.ready(s):
            response["move"] = self.move(s)
        return response


class Calibration:
    """One finite, explicitly held leg. No transition to snaps or another RUN."""

    def __init__(self, schema, data, sample):
        self.policy = schema["gravity"]["sweep"]
        guide = schema["gravity"]["calibration"]
        values = data.get("settings")
        self.leg = data["calibration"]
        require(
            sample.epoch is not None and data.get("clearance") is True,
            "Confirm clearance on firmware with continuous shaft tracking.",
        )
        require(
            isinstance(values, dict)
            and type(self.leg) is int
            and abs(self.leg) <= guide["levels"],
            "Check calibration selection.",
        )
        self.last = 0
        self.distance = 0
        if self.leg == 0:
            arc = data.get("oscillation")
            require(
                isinstance(arc, dict)
                and arc.get("profile") == "sine"
                and arc.get("period") == values.get("duration") == guide["arc_ms"]
                and arc.get("second_period") == 0,
                "Use one slow round trip.",
            )
            return
        rpm = self.leg * self.policy["min_speed"]
        ramp = values.get("ramp")
        require(
            "oscillation" not in data
            and values.get("mode") == schema["modes"]["velocity"]["wire"]
            and values.get("goal") == round(rpm * 1000)
            and type(ramp) is int
            and ramp > 0,
            "Check signed calibration speed.",
        )
        duration = math.ceil(
            abs(rpm) * 1000000 / ramp
            + self.policy["settle_ms"]
            + (360 + self.policy["overrun_deg"]) * 1000 / (6 * abs(rpm))
        )
        require(
            values.get("duration") == duration <= self.policy["timeout_ms"],
            "Check the finite calibration timer.",
        )

    def stop(self, sample):
        if not self.leg or sample.state != "drive":
            return False
        self.distance += abs(wrap(sample.position - self.last))
        self.last = sample.position
        return self.distance >= (1 + self.policy["extra_turns"]) * TURN
