"""Motor-only adaptive observer and offline comparisons."""

import numpy as np

from robot.control import pendulum, pendulum_rig, swing
from robot.control import swing_trials as trials


def gains(cfg, knots, *, persistent=True):
    """Schedule a 1 kHz Kalman correction for four states and five fixed errors.

    Parameter states are deviations from nominal in units of one trial sigma.
    The lower coordinate is relative to encoder zero, including in feedback.
    """
    return scheduled_gains(cfg, swing.linearize(cfg, knots), persistent=persistent)


def scheduled_gains(cfg, model, *, persistent=True):
    v = pendulum_rig.physical(cfg)
    ref, cmd, current, f, u = model
    lower, upper, speed, _ = ref[:-1].T
    a, b, d, _, _ = pendulum_rig.mechanics(v)
    c = b * np.cos(lower - upper)
    # Equal and opposite hinge torques, integrated with the same Euler step.
    j = np.column_stack((-(d + c), a + c)) * (0.001 / (a * d - c * c))[:, None]
    hinge = np.column_stack((j * 0.001, j))
    # Differentiate the first-order current filter w.r.t. its lag in ms.
    decay = np.exp(-1 / v["lag_ms"])
    derivative = np.empty_like(current)
    slope = previous = 0.0
    for i, request in enumerate(cmd[:-1]):
        slope = decay * (slope + (previous - request) / v["lag_ms"] ** 2)
        derivative[i] = slope
        previous = current[i]

    transition = np.tile(np.eye(9), (len(f), 1, 1))
    transition[:, :4, :4] = f
    transition[:, :4, 4] = u * current[:, None] * trials.RELATIVE["nm_a"]
    transition[:, :4, 5] = (
        -u
        * np.tanh(speed / v["transition_rad_s"])[:, None]
        * (v["drag_nm"] * trials.RELATIVE["drag_nm"] / v["nm_a"])
    )
    transition[:, :4, 6] = -u * trials.BIAS_NM / v["nm_a"]
    transition[:, :4, 7] = u * derivative[:, None] * trials.LAG_MS
    transition[:, :4, 8] = (f[:, :, 0] - np.eye(4)[0]) * np.deg2rad(trials.ZERO_DEG)
    # At upright, linearizing tanh at exactly zero overstates damping during
    # motion. Omit its slope in covariance only. Prediction retains full drag.
    catch = swing.catch_time(cfg)
    transition[catch:, :4, 2] += (
        u[catch:] * v["drag_nm"] / v["transition_rad_s"] / v["nm_a"]
    )

    step, sigma, _ = pendulum.measurements(cfg)
    variance = step[0] ** 2 * (sigma[0] ** 2 + 1 / 12)
    # Design noise in A and N m. These do not change simulated disturbances.
    q = (
        u[:, :, None] * u[:, None, :] * 0.018**2
        + hinge[:, :, None] * hinge[:, None, :] * 0.002**2
    )
    p = np.diag(
        [variance, np.deg2rad(trials.UPPER_DEG) ** 2, 1e-8, 1e-8]
        + [float(persistent)] * 5
    )
    result = np.empty((len(f), 9))
    for i, matrix in enumerate(transition):
        p = matrix @ p @ matrix.T
        p[:4, :4] += q[i]
        result[i] = p[:, 0] / (p[0, 0] + variance)
        p -= result[i, :, None] * p[:1]
    return result


class Observer:
    """One independent parameter estimate per release. Inputs are board signals."""

    def __init__(self, cfg, correction):
        self.v = pendulum_rig.physical(cfg)
        self.params = pendulum_rig.mechanics(self.v)
        self.mix = cfg["observer"]["current_correction"]
        self.correction = correction

    def __call__(self, t, est, command, measured, lower, gain=None):
        if t == 1:
            self.errors = np.zeros((5, len(lower)))
            self.filtered = np.zeros_like(lower)
        torque, drag, bias, lag, zero = self.errors
        v = self.v
        model = v | {
            "nm_a": v["nm_a"] * (1 + trials.RELATIVE["nm_a"] * torque),
            "drag_nm": v["drag_nm"] * (1 + trials.RELATIVE["drag_nm"] * drag),
            "bias_nm": v["bias_nm"] + trials.BIAS_NM * bias,
        }
        ms = np.maximum(0.001, v["lag_ms"] + trials.LAG_MS * lag)
        self.filtered += (1 - np.exp(-1 / ms)) * (command - self.filtered)
        self.filtered += self.mix * (measured - self.filtered)
        offset = np.deg2rad(trials.ZERO_DEG) * zero
        state = (est[0] + offset, *est[1:])
        prediction = np.array(
            swing.advance(self.params, model, state, self.filtered, 0.001)
        )
        prediction[0] -= offset
        if self.correction is not None:
            gain = self.correction[t - 1]
        correction = gain[:, None] * (lower - prediction[0])
        self.errors = np.clip(self.errors + correction[4:], -4, 4)
        return prediction + correction[:4]


class Trace:
    """Record only active releases. Attribute simultaneous exposure trips to heat."""

    def __init__(self, n, history=False):
        self.failed = np.zeros((2, n), bool)
        self.speed_ms = np.zeros(n, dtype=int)
        self.simultaneous = self.caught = 0
        self.history = [] if history else None

    def record(self, t, state, est, lost, speed, heat):
        crossing = ~lost & speed
        self.simultaneous += int((crossing & heat).sum())
        self.speed_ms[crossing & ~heat] = t
        if self.history is not None and t % 5 == 0:
            errors = np.abs(np.rad2deg(est[1::2] - state[1::2]))
            errors[:, lost] = np.nan
            self.history.append(errors.astype(np.float32))


def compare(cfg, knots, *, batch=None):
    """Paired releases, identical reference, feedback and limits in each arm."""
    n = trials.SEARCH if batch is None else trials.CHECK
    variants = {
        "Legacy": swing.schedule(cfg, knots, legacy=True),
        "Adaptive": swing.schedule(cfg, knots),
    }
    if batch is None:
        variants["Fixed parameters"] = swing.schedule(cfg, knots, persistent=False)
    results, traces = {}, {}
    for name, table in variants.items():
        trace = Trace(n, history=batch is None and name != "Fixed parameters")
        r = swing.validate(cfg, table, batch=batch, trace=trace)
        angle, speed = trace.failed
        results[name] = {
            "trials": n,
            "caught": trace.caught,
            "within": n - r["lost"],
            "settled": r["wins"],
            "speed": int(np.count_nonzero(trace.speed_ms)),
            "speed_and_heat": trace.simultaneous,
            "final_angle_misses": int(angle.sum()),
            "final_speed_misses": int(speed.sum()),
        }
        if trace.history is not None:
            traces[name] = trace
    return results, traces


def pretrip(traces):
    """Pair errors on a fixed cohort through the last sample before a speed trip."""
    trip = traces["Legacy"].speed_ms
    offsets = np.arange(-200, 1, 5)
    # Samples are at 5,10,... ms. Round each baseline trip down to that grid.
    end = trip // 5 - 1
    selected = (end >= len(offsets) - 1) & (
        end < min(len(t.history) for t in traces.values())
    )
    releases = np.flatnonzero(selected)
    if not len(releases):
        return {}
    times = end[selected][None, :] + offsets[:, None] // 5
    paired = {
        name: np.stack(trace.history).transpose(0, 2, 1)[times, releases]
        for name, trace in traces.items()
    }
    valid = np.logical_and.reduce(
        [np.isfinite(errors).all(axis=(0, 2)) for errors in paired.values()]
    )
    if not valid.any():
        return {}
    plots = {}
    for i, (label, unit) in enumerate((("angle", "°"), ("speed", "°/s"))):
        plots[label] = {
            "title": f"Upper-link {label} error · {valid.sum()} paired speed trips",
            "kind": "line",
            "x": {
                "label": "Time relative to legacy speed trip",
                "unit": "ms",
                "values": offsets.tolist(),
            },
            "y": {"label": "Median absolute error", "unit": unit},
            "series": [
                {"name": name, "y": np.median(errors[:, valid, i], axis=1).tolist()}
                for name, errors in paired.items()
            ],
        }
    return plots


def noise_study(cfg, knots, n=512):
    """Matched plant, one noise source at a time, unchanged observer gains."""
    table = swing.schedule(cfg, knots, legacy=True)
    adaptive_table = swing.schedule(cfg, knots)
    matched = next(c for c in cfg["conditions"] if c["name"] == "Matched")
    wins = {}
    for case in ("none", "encoder", "meter", "ripple", "all"):
        noise = cfg["noise"].copy()
        motor = cfg["motor"].copy()
        if case not in ("encoder", "all"):
            noise["rotor_counts"] = 0
        if case not in ("meter", "all"):
            noise["moving_ma"] = 0
        if case not in ("ripple", "all"):
            motor["ripple_ma"] = 0
        wins[case] = {}
        for name, schedule in (("Legacy", table), ("Adaptive", adaptive_table)):
            result = swing.validate(
                cfg | {"noise": noise, "motor": motor},
                schedule,
                matched,
                n + 1,
            )
            # The first release is always the noise-free replay.
            wins[case][name] = result["wins"] - int(result["nominal"])
    return {"trials": n, "settled": wins}
