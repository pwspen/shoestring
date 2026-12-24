"""Read-only 1 kHz observer replay in rotor counts and milliseconds."""

import itertools
from dataclasses import dataclass

import numpy as np
from scipy.linalg import solve_discrete_are

from robot import firmware_limits
from robot.dashboard import motor_schema
from robot.firmware_limits import OUTPUT_COUNTS

RAD = 2 * np.pi / OUTPUT_COUNTS
WINDOW = 20  # unit: carriers summed in each 1 ms motion sample
F = np.array([[1, 1, 0.5], [0, 1, 1], [0, 0, 1.0]])
B = np.array([0.5, 1, 0])


class Tuning:
    def __init__(self):
        schema = motor_schema.load()
        self.model = schema["observers"]
        self.search = s = schema["observer_search"]
        self.hz = np.arange(s["eso_min_hz"], s["eso_max_hz"] + 1)
        self.baseline = schema["fields"]["observer"]["default"]
        self.walks = np.geomspace(
            s["walk_min_ma"], s["walk_max_ma"], s["walk_candidates"]
        )


FAMILIES = ("10 Hz ESO", "Tuned ESO", "Steady KF", "Dynamic KF", "Adaptive KF")
HORIZONS = (1, 2, 5, 10, 15, 20, 25, 35, 50, 75, 100)
MIN_SAMPLES = 1000  # fixed: the offline benchmark needs one second of trace


@dataclass
class Trace:
    angle: np.ndarray
    current: np.ndarray
    gain: float

    @property
    def scale(self):
        return self.gain * 1e-6 / RAD  # counts/ms² per A


def decode(item, gain):
    words = np.asarray(item["words"], dtype=np.int64)
    counts = ((words + 256) & 511) - 256
    sums = words.astype(np.int32) >> 9
    lim = firmware_limits.load()
    if (
        not MIN_SAMPLES <= len(words) <= lim["trace"]["samples"]
        or np.any(abs(counts) >= lim["motion"]["window_counts"])
        or np.any(abs(sums) > lim["protection"]["max_current_ma"] * WINDOW)
    ):
        raise ValueError("Need a valid motion trace of at least one second.")
    return Trace(counts.cumsum(), sums / (WINDOW * 1000.0), gain)


def simulate(seed):
    rng = np.random.default_rng(seed)
    t = np.arange(3200) / 1000
    moving = np.maximum(t - 0.85, 0)
    phase = rng.uniform(0, 1)
    current = 0.07 * np.sin(13 * moving) + 0.035 * np.sin(33 * moving + phase) * (
        moving > 0
    )
    angle = np.zeros(len(t))
    velocity = 0.0
    for i in range(1, len(t)):
        a = (
            195.3125 * current[i]
            - 2 * velocity
            - 1.2 * np.tanh(velocity * 10)
            - 3 * np.sin(angle[i - 1])
        )
        angle[i] = angle[i - 1] + velocity * 0.001 + a * 0.5e-6
        velocity += a * 0.001
    return Trace(
        np.rint(angle / RAD + rng.normal(0, 0.55, len(t))),
        current + rng.normal(0, 0.002, len(t)),
        195.3125,
    )


def quiet(trace, tuning=None):
    s = (tuning or Tuning()).search
    # Require a contiguous low-motion segment, and discard its warmup.
    spans = np.ptp(
        np.lib.stride_tricks.sliding_window_view(trace.angle, s["quiet_ms"]), axis=1
    )
    starts = np.flatnonzero(spans <= s["quiet_counts"])
    if starts.size:
        i = int(starts[0])
        return slice(i + s["warmup_ms"], i + s["quiet_ms"])
    return None


def eso_gains(hz):
    p = np.exp(-2 * np.pi * hz / 1000)
    h = 1 - p
    return np.column_stack((1 - p**3, 1.5 * h * h * (1 + p), h**3))


@dataclass
class Replay:
    states: np.ndarray
    covariance: np.ndarray
    walks: np.ndarray
    variance: float


def replay(trace, variance, hide=False, *, tuning=None):
    """Parallel candidates. Q adds a disturbance increment after each motion step."""
    tuning = tuning or Tuning()
    o = tuning.model
    search = tuning.search
    q = (tuning.walks * trace.scale / 1000) ** 2
    m = len(q)
    fixed = eso_gains(tuning.hz)
    prior = np.array(
        [
            solve_discrete_are(F.T, np.eye(3, 1), np.diag([0, 0, value]), [[variance]])
            for value in q
        ]
    )
    steady = prior[:, :, 0] / (prior[:, 0, 0, None] + variance)
    gains = np.vstack([fixed, steady, steady, steady])
    # Dynamic and adaptive start near rest with uncertain acceleration.
    cov = np.tile(
        np.diag(
            [
                variance,
                o["initial_speed_counts_ms"] ** 2,
                (o["initial_disturbance_ma"] * trace.scale / 1000) ** 2,
            ]
        ),
        (2 * m, 1, 1),
    )
    x = np.zeros_like(gains)
    n = len(trace.angle)
    states = np.empty((n, len(x), 3))
    history = np.empty((n, 3 * m, 3, 3))
    walks = np.tile(q, (n, 3))
    multiplier = np.ones(m)
    u = trace.current.copy()
    if hide:
        u[n // 2 : n // 2 + search["step_ms"]] -= search["step_ma"] / 1000
    for i, (position, amp) in enumerate(zip(trace.angle, u, strict=True)):
        x = x @ F.T + B * (amp * trace.scale)
        error = position - x[:, 0]
        pred = F @ cov @ F.T
        walks[i, -m:] *= multiplier
        pred[:, 2, 2] += walks[i, m:]
        s = pred[:, 0, 0] + variance
        k = pred[:, :, 0] / s[:, None]
        gains[-2 * m :] = k
        cov = pred - k[:, :, None] * pred[:, None, 0, :]
        history[i, :m] = prior - steady[:, :, None] * prior[:, None, 0, :]
        history[i, m:] = cov
        x += gains * error[:, None]
        states[i] = x
        # Bounded innovation matching heuristic. Keep sensor R fixed.
        nis = error[-m:] ** 2 / s[-m:]
        multiplier = np.clip(
            multiplier * np.exp(o["adapt_rate"] * (np.minimum(nis, o["nis_cap"]) - 1)),
            o["min_scale"],
            o["max_scale"],
        )
    return Replay(states, history, walks, variance)


def errors(trace, states, horizon):
    """Condition on measured future input, never on future encoder values."""
    h = horizon
    weights = np.arange(h) + 0.5
    displacement = np.convolve(trace.current[1:], weights, "valid") * trace.scale
    predicted = states[:-h] @ [1, h, h * h * 0.5]
    return (trace.angle[h:] - displacement)[:, None] - predicted


def choose(trace, run, tuning):
    search = tuning.search
    scores = sum(
        np.mean(errors(trace, run.states, h)[search["warmup_ms"] :] ** 2, axis=0) / h**2
        for h in search["fit_ms"]
    )
    starts = [
        0,
        len(tuning.hz),
        len(tuning.hz) + len(tuning.walks),
        len(tuning.hz) + 2 * len(tuning.walks),
        len(scores),
    ]
    return [int(tuning.baseline - tuning.hz[0])] + [
        int(a + scores[a:b].argmin()) for a, b in itertools.pairwise(starts)
    ]


def forecast(run, columns, horizon):
    """Measurement variance at horizon, freezing the local walk intensity."""
    h = horizon
    v = np.array([1, h, h * h * 0.5])
    cov = run.covariance[:-h, columns]
    return (
        v @ cov @ v
        + run.variance
        + run.walks[:-h, columns] * 0.25 * np.sum(np.arange(h, dtype=float) ** 4)
    )


def rms(x):
    return np.sqrt(np.mean(x * x, axis=0))


def analyze(train, test):
    tuning = Tuning()
    search = tuning.search
    segment = quiet(train, tuning)
    variance = (
        max(1 / 12, float(np.var(train.angle[segment])))
        if segment
        else tuning.model["encoder_sigma_counts"] ** 2
    )
    chosen = choose(train, replay(train, variance, tuning=tuning), tuning)
    run = replay(test, variance, tuning=tuning)
    hidden = replay(test, variance, True, tuning=tuning)
    n = len(test.angle)
    ma = 1000 / test.scale
    response = (
        hidden.states[n // 2 : n // 2 + search["step_ms"], :, 2]
        - run.states[n // 2 : n // 2 + search["step_ms"], :, 2]
    ) * ma
    segment = quiet(test, tuning)
    noise = np.std(run.states[segment, :, 2], axis=0) * ma if segment else None
    points = []
    for j, series in enumerate(response.T):
        crossings = np.flatnonzero(
            series >= search["step_ma"] * search["detection_fraction"]
        )
        points.append(
            {
                "delay": int(crossings[0] + 1) if crossings.size else None,
                "noise": float(noise[j]) if segment else None,
                "tuning": f"{tuning.hz[j]} Hz"
                if j < len(tuning.hz)
                else f"{tuning.walks[(j - len(tuning.hz)) % len(tuning.walks)]:.3g} mA",
                "family": 1
                if j < len(tuning.hz)
                else 2 + (j - len(tuning.hz)) // len(tuning.walks),
            }
        )
    selected = run.states[:, chosen]
    cols = np.array(chosen[2:]) - len(tuning.hz)
    prediction, coverage = [], []
    for h in HORIZONS:
        err = errors(test, selected, h)[search["warmup_ms"] :]
        prediction.append((rms(err) * RAD * 180 / np.pi).tolist())
        sd = np.sqrt(forecast(run, cols, h)[search["warmup_ms"] :])
        coverage.append(
            [np.mean(abs(err[:, 2:]) <= z * sd, axis=0).tolist() for z in (1, 2, 3)]
        )
    rpm = RAD * 60000 / (2 * np.pi)
    bands = np.sqrt(run.covariance[:, cols, 2, 2]) * ma
    return {
        "points": points,
        "search": search,
        "chosen": chosen,
        "names": FAMILIES,
        "horizons": HORIZONS,
        "prediction": prediction,
        "coverage": coverage,
        "gain": test.gain,
        "sigma": variance**0.5,
        "learned": quiet(train, tuning) is not None,
        "quiet": segment.start if segment else None,
        "velocity": (selected[:, :, 1] * rpm).round(5).tolist(),
        "disturbance": (selected[:, :, 2] * ma).round(4).tolist(),
        "bands": bands.round(4).tolist(),
        "response": response[:, chosen].round(4).tolist(),
    }


def demo():
    return analyze(simulate(41), simulate(73))


def benchmark(log, query):
    if not query:
        return demo()
    keys = [query.get(name, [""])[0] for name in ("train", "test")]
    if not all(keys) or keys[0] == keys[1]:
        raise ValueError("Select two distinct recordings.")
    items = {row["id"]: row for row in log.motion_traces(keys)}
    if len(items) != 2:
        raise ValueError("Recording unavailable.")
    gain = float(query.get("gain", ["0"])[0])
    low, high = (x / 100 for x in firmware_limits.load()["ladrc"]["gain_centi"])
    if not low <= gain <= high:
        raise ValueError(f"Enter a common gain from {low:g} to {high:g} rad/s²/A.")
    return analyze(*(decode(items[key], gain) for key in keys))
