"""Identify a vertical-plane eccentric load from constant-speed XDrive runs."""

import math

import numpy as np

from robot.xdrive import require

TURN = 360000  # gearbox output millidegrees
# Low-frequency group delay of the sampled 10 Hz triple-pole observer,
# including the half-sample acceleration term. See motion::observe.
LAG = (0.5 + 3 / math.expm1(2 * math.pi * 10 / 1000)) / 1000


def wrap(angle):
    return (angle + TURN // 2) % TURN - TURN // 2


def harmonic(angle, signal):
    """Fit c + A sin(theta - up), with A positive and angles in radians."""
    x = np.column_stack((np.ones_like(angle), np.sin(angle), np.cos(angle)))
    coef = np.linalg.lstsq(x, signal, rcond=None)[0]
    _, sine, cosine = coef
    amplitude = math.hypot(sine, cosine)
    phase = math.degrees(math.atan2(-cosine, sine)) % 360
    residual = np.mean((signal - x @ coef) ** 2)
    return phase, amplitude, float(1 - residual / max(np.var(signal), 1e-12))


def fit(rows, goal):
    """Compare the gravity component of -Iq and the signed LADRC disturbance."""
    require(
        goal and len(rows) >= 100, "Need at least two complete turns at steady speed."
    )
    data = np.array(rows, dtype=float)
    tick, angle, speed, ramp, current, disturbance, flags = data.T
    # Skip the initial ramp and settling. Never interpolate across a dropout.
    steady = np.flatnonzero(abs(ramp - goal) <= 2)
    require(len(steady) > 0, "The velocity ramp never settled.")
    elapsed = (tick - tick[steady[0]]) % 2**32
    index = np.flatnonzero((elapsed >= 10000) & (elapsed < 2**31))
    require(len(index) >= 100, "Too little steady motion.")
    tick, angle, speed, ramp, current, disturbance, flags = data[index].T
    distance = np.unwrap(np.deg2rad(angle / 1000)) * np.sign(goal)
    distance = (distance - distance[0]) / (2 * np.pi)
    turns = min(3, int(distance[-1]))
    require(turns >= 2, "Need at least two complete turns after settling.")
    use = (distance >= 0) & (distance < turns)
    require(
        np.all(np.diff(tick[use]) % 2**32 <= 1600), "Telemetry gap during rotation."
    )
    require(
        np.all(speed[use] * goal > 0)
        and np.std(speed[use] - goal) < 0.15 * abs(goal)
        and abs(np.mean(speed[use]) - goal) < 0.1 * abs(goal),
        "Speed varied too much. Check for sticking or saturation.",
    )
    require(
        np.mean((flags[use].astype(int) & (1 | 2 | 8)) != 0) < 0.02,
        "Current, voltage or heat limiting during rotation.",
    )
    # Equal angular weighting keeps slow parts of the turn from dominating.
    # At steady speed the motor counters gravity. The observer reports the
    # opposite sign and lags by roughly 47 ms.
    laps = []
    for lap in range(turns):
        segment = (distance >= lap) & (distance < lap + 1)
        bins = (angle[segment] % TURN // 10000).astype(int)
        count = np.bincount(bins, minlength=36)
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
                [np.bincount(bins, weights=v, minlength=36) / count for v in values.T]
            )
        )
    sine, cosine, iq, observer = np.mean(laps, axis=0)
    angle = np.arctan2(sine, cosine)
    up, amps, quality = harmonic(angle, iq)
    obs_up, accel, obs_quality = harmonic(
        angle - goal * math.pi / 30000 * LAG, observer
    )
    phases = [harmonic(np.arctan2(s, c), i)[0] for s, c, i, _ in laps]
    spread = max(abs(wrap((p - up) * 1000)) / 1000 for p in phases)
    agreement = abs(wrap((obs_up - up) * 1000)) / 1000
    require(
        amps >= 10 and quality >= 0.7 and obs_quality >= 0.7 and accel > 0,
        "Weak or non-sinusoidal gravity signal.",
    )
    require(
        spread <= 6 and agreement <= 8,
        "Inconsistent phase between turns or with LADRC.",
    )
    return {
        "up": round(up * 1000) % TURN,
        "iq_ma": round(amps, 2),
        "adrc": round(accel, 3),
        "adrc_up": round(obs_up, 2) % 360,
        "spread": round(spread, 2),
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


def history(run):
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
    result = fit(rows, run["settings"]["goal"])
    return {
        "Up from start · °": result["up"] / 1000,
        "Gravity Iq amplitude · mA": result["iq_ma"],
        "LADRC amplitude · rad/s²": result["adrc"],
        "LADRC up, lag corrected · °": result["adrc_up"],
        "Turns": result["turns"],
        "Max phase deviation · °": result["spread"],
        "Iq R²": result["r2"],
        "LADRC R²": result["observer_r2"],
    }


class Sweep:
    """Single-session reference. Never authorize motion from a historical log."""

    def __init__(self, run, config):
        self.goal = config["goal"]
        require(
            config["mode"] == 1 and 2000 <= abs(self.goal) <= 15000,
            "Choose a signed velocity of 2–15 rpm.",
        )
        require(100 <= config["ms"] <= 120000, "Sweep time must be 100–120000 ms.")
        self.run = run
        self.rows = []
        self.steady = None
        self.progress = 0
        self.total = 0
        self.result = {}
        self.error = ""

    def sample(self, s):
        if s.run != self.run or s.state == "fault":
            self.result = {}
            self.error = "Sweep reference lost."
            return False
        if s.state == "idle" and s.gate_off and not self.result and not self.error:
            try:
                self.result = fit(self.rows, self.goal)
            except ValueError as exc:
                self.error = str(exc)
            self.rows.clear()
        if s.state != "drive" or self.error or self.result:
            return False
        step = wrap(s.position - self.rows[-1][1]) if self.rows else 0
        self.total += abs(step)
        self.rows.append(row(s))
        if self.steady is None and abs(s.reference_mrpm - self.goal) <= 2:
            self.steady = s.tick
        if self.steady is not None and (s.tick - self.steady) % 2**32 >= 10000:
            self.progress += step * (1 if self.goal > 0 else -1)
        if self.total >= 5 * TURN or len(self.rows) >= 6500:
            self.error = "Sweep stopped before three steady turns."
        return self.progress >= 3 * TURN + 5000 or bool(self.error)

    def status(self, s):
        response = dict(
            run=self.run,
            progress=round(self.progress / TURN, 2),
            error=self.error,
            **self.result,
        )
        if self.result and s.run == self.run and s.state == "idle" and s.gate_off:
            response["move"] = wrap(self.result["up"] - s.position)
        return response
