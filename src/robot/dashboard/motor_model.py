"""Passive identification of a single eccentric load, in output radians and mA."""

import math
from collections import deque
from types import SimpleNamespace

import numpy as np

from robot.dashboard import motor_shadow
from robot.dashboard.motor_ekf import GainFilter
from robot.dashboard.motor_policy import TICKS_MS, TICKS_S
from robot.xdrive import require


def observation(rows, half):
    """Integrate the equation of motion against a triangular time window.

    Two adjacent secant velocities give the exact triangle-weighted mean
    acceleration, without differentiating the delayed firmware speed. Apply
    the same weighting to measured current and the gravity regressors.
    """
    ticks, angle, current, voltage = np.asarray(rows, dtype=float).T
    time = (ticks - ticks[0]) % 2**32 / TICKS_S
    angle = np.unwrap(np.deg2rad(angle / 1000))
    middle, end = time[half], time[-1]
    left = (angle[half] - angle[0]) / middle
    right = (angle[-1] - angle[half]) / (end - middle)
    accel = (right - left) * 2 / end
    weights = np.interp(time[1:-1], [0, middle, end], [0, 1, 0])
    weights *= (time[2:] - time[:-2]) / end
    # Integration by parts gives mean speed from the mean angle on each side.
    area = (angle[1:] + angle[:-1]) * np.diff(time) / 2
    speed = (area[half:].sum() / (end - middle) - area[:half].sum() / middle) * 2 / end
    center = angle[1:-1]
    return (
        accel,
        speed,
        np.sign(speed),
        weights @ np.sin(center),
        weights @ np.cos(center),
        1,
        weights @ current[1:-1],
        angle[half],
        weights @ voltage[1:-1],
    )


def solve(model):
    """Fit Iq = a α + b ω + c sign(ω) + d sin(θ) + e cos(θ) + f."""
    limits, policy = model.limits, model.policy
    require(
        len(model.rows) >= limits["min_windows"], "Waiting for more moving samples."
    )
    ticks, rows = zip(*model.rows, strict=False)
    data = np.asarray(rows)
    x, y = data[:, :6], data[:, 6]
    angles = np.sort(data[:, 7] % math.tau)
    coverage = 360 - np.rad2deg(np.diff(angles, append=angles[0] + math.tau).max())
    require(coverage >= policy["min_arc_deg"], "Need a wider range of angles.")
    speed = x[:, 1]
    for sign in (-1, 1):
        count = np.count_nonzero(speed * sign >= limits["min_bidirectional_rad_s"])
        require(
            count * 1000 >= model.hz * policy["min_direction_ms"],
            "Need motion in both directions to separate friction from bias.",
        )
    require(
        np.std(x[:, 0]) >= limits["min_accel_std_rad_s2"],
        "Need acceleration and braking.",
    )

    # A second fit limits the influence of isolated load spikes. Evaluate the
    # residual on ALL windows so sustained disturbances still reject the fit.
    def fit(matrix, current):
        scale = np.linalg.norm(matrix, axis=0)
        require(np.all(scale > 0), "Need more varied motion.")
        coeff, _, rank, singular = np.linalg.lstsq(matrix / scale, current, rcond=None)
        require(
            rank == len(scale) and singular[0] < limits["max_condition"] * singular[-1],
            "Need more independent changes in speed and angle.",
        )
        return coeff / scale

    residual = abs(x @ fit(x, y) - y)
    weights = np.sqrt(policy["outlier_ma"] / np.maximum(residual, policy["outlier_ma"]))
    params = fit(x * weights[:, None], y * weights)
    a, b, c, d, e, f = params
    rms = math.sqrt(np.mean((x @ params - y) ** 2))
    require(
        a > 0 and b >= 0 and c >= 0 and rms < np.std(x[:, 0] * a),
        "Inertia or friction unresolved. Need varied acceleration.",
    )
    require(
        rms < limits["max_residual_fraction"] * np.std(y),
        "Poor fit. Check for contact or a changing load.",
    )
    amplitude = math.hypot(d, e)
    # Counter-gravity current is -A sin(theta - up), as in gravity.fit.
    up = (
        round(math.degrees(math.atan2(e, -d)), 2) % 360
        if amplitude >= model.signal_ma
        else None
    )
    result = {
        "gain": round(float(1000 / a), 2),
        "viscous": round(float(b), 2),
        "coulomb": round(float(c), 2),
        "gravity": round(amplitude, 2),
        "up": up,
        "bias": round(float(f), 2),
        "rms": round(rms, 2),
        "arc": round(float(coverage), 1),
    }
    try:
        information = x.T @ (weights[:, None] ** 2 * x)
        horizon = max(
            model.shadow["correlation_ms"] * TICKS_MS,
            2 * model.half * TICKS_S / model.hz,
        )
        elapsed = (np.asarray(ticks, dtype=np.int64) - ticks[0]) % 2**32
        blocks = len(rows) * TICKS_S / (model.hz * horizon)
        require(blocks >= 2, "Need longer motion to estimate uncertainty.")
        cov = motor_shadow.covariance(
            x, y - x @ params, weights**2, information, elapsed, horizon
        )
        result.update(motor_shadow.uncertainty(params, cov, up is not None, blocks))
        result["shadow"] = motor_shadow.rank(model, data, params, cov, information, rms)
    except (ValueError, np.linalg.LinAlgError) as exc:
        result["shadow"] = {"reason": str(exc)}
    return result


class RodModel:
    """One run, one angle frame. Owned by the log worker or history reader."""

    def __init__(self, schema, hz, gap_ticks, run, settings=None):
        self.run = run
        self.hz = hz
        self.gap = gap_ticks
        self.limits = schema["identification"]["mechanical"]
        self.policy = schema["identification"]["rod"]
        self.shadow = schema["identification"]["shadow"]
        self.max_resistance = schema["identification"]["electrical"][
            "max_resistance_ohm"
        ]
        self.settings = settings
        self.signal_ma = schema["gravity"]["fit"]["min_signal_ma"]
        self.half = max(1, math.ceil(self.limits["window_ms"] * hz / 2000))
        self.window = deque(maxlen=2 * self.half + 1)
        self.memory = self.policy["memory_s"] * TICKS_S
        self.rows = deque(maxlen=self.policy["memory_s"] * hz)
        self.last_fit = self.previous = None
        self.result = None
        self.ekf = (
            GainFilter(settings, self.policy["refresh_ms"])
            if settings and settings.get("mode") == 6
            else None
        )
        self.slow = deque(maxlen=self.window.maxlen)

    def observe(self, s):
        if s.run != self.run or s.state != "drive":
            self.slow.clear()
            self.window.clear()
            return
        while self.rows and (s.tick - self.rows[0][0]) % 2**32 > self.memory:
            self.rows.popleft()
        limits = self.limits
        if self.previous is not None:
            dt = (s.tick - self.previous.tick) % 2**32
            if not 0 < dt <= self.gap or s.speed * self.previous.speed <= 0:
                self.slow.clear()
                self.window.clear()
        self.previous = s
        # Speed limiting and slew change the request. Measured q remains usable.
        if (
            s.constraints & (1 | 2 | 8)
            or abs(s.d) > limits["max_d_ma"]
            or s.headroom_mv < limits["min_headroom_mv"]
            or not s.speed
        ):
            self.slow.clear()
            self.window.clear()
            if self.ekf:
                self.ekf.record(s)
            return
        row = (s.tick, s.position, s.q, s.vq_mv)
        speed = abs(s.speed) * math.pi / 30000
        if self.ekf:
            if speed < 0.01:
                self.slow.clear()
            else:
                self.slow.append(row)
                if len(self.slow) == self.slow.maxlen:
                    self.ekf.correct(observation(self.slow, self.half))
                    self.slow.clear()
                    self.slow.append(row)
            self.ekf.record(s)
        if speed < limits["min_speed_rad_s"]:
            self.window.clear()
            return
        self.window.append(row)
        if len(self.window) == self.window.maxlen:
            self.rows.append((s.tick, observation(self.window, self.half)))

    def refresh(self):
        try:
            values = solve(self)
        except np.linalg.LinAlgError:
            values = {"reason": "Could not separate model coefficients."}
        except ValueError as exc:
            values = {"reason": str(exc)}
        if self.ekf:
            values["ekf"] = self.ekf.snapshot()
        # Publish once. The telemetry stream deduplicates snapshots by identity.
        self.result = {"windows": len(self.rows), **values}

    def update(self, sample):
        self.observe(sample)
        if sample.state == "fault":
            self.result = {"reason": "Run faulted. Fit discarded.", "windows": 0}
        elif (
            sample.state == "drive"
            and (
                self.last_fit is None
                or (sample.tick - self.last_fit) % 2**32
                >= self.policy["refresh_ms"] * TICKS_MS
            )
        ) or (self.last_fit is not None and sample.state in ("stopping", "idle")):
            self.refresh()
            self.last_fit = sample.tick if sample.state == "drive" else None


def replay(run, schema):
    """Recompute a saved run using its own polling rate and current fit settings."""
    if run["settings"]["mode"] in (4, 7, 8) or run["outcome"] != "Idle":
        return None
    model = RodModel(
        schema, run["poll_hz"], run["gap_ticks"], run["run"], run["settings"]
    )
    # Use the controller clock, since the actual sample count varies. Retain
    # the start of windows whose final sample still falls inside the horizon.
    samples = run["samples"]
    start = len(samples)
    while start and samples[start - 1]["state"] != "drive":
        start -= 1
    if not start:
        return None
    end = samples[start - 1]["tick"]
    while start and (end - samples[start - 1]["tick"]) % 2**32 <= model.memory:
        start -= 1
    for s in samples[0 if model.ekf else max(0, start - 2 * model.half) :]:
        model.observe(SimpleNamespace(**s))
    model.refresh()
    return model.result
