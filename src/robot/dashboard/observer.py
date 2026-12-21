"""Read-only 1 kHz observer replay in rotor counts and milliseconds."""

import itertools
from dataclasses import dataclass
from functools import lru_cache

import numpy as np
from scipy.linalg import solve_discrete_are

RAD = 2 * np.pi / (16384 * 8)
F = np.array([[1, 1, 0.5], [0, 1, 1], [0, 0, 1.0]])
B = np.array([0.5, 1, 0])
HZ = np.arange(2, 51)
# Candidate disturbance random walk standard deviations, mA per tick.
WALKS = np.geomspace(0.01, 20, 9)
FAMILIES = ("10 Hz ESO", "Tuned ESO", "Steady KF", "Dynamic KF", "Adaptive KF")
HORIZONS = (1, 2, 5, 10, 15, 20, 25, 35, 50, 75, 100)
MIN_SAMPLES = 1000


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
    if (
        not MIN_SAMPLES <= len(words) <= 4096
        or np.any(abs(counts) > 141)
        or np.any(abs(sums) > 140000)
    ):
        raise ValueError("Need a valid motion trace of at least one second.")
    return Trace(counts.cumsum(), sums / 20000.0, gain)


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


def quiet(trace):
    # Require a contiguous low-motion segment, and discard its first 200 ms.
    spans = np.ptp(np.lib.stride_tricks.sliding_window_view(trace.angle, 600), axis=1)
    starts = np.flatnonzero(spans <= 5)
    if starts.size:
        i = int(starts[0])
        return slice(i + 200, i + 600)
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


def replay(trace, variance, hide=False):
    """Parallel candidates. Q adds a disturbance increment after each motion step."""
    q = (WALKS * trace.scale / 1000) ** 2
    m = len(q)
    fixed = eso_gains(HZ)
    prior = np.array(
        [
            solve_discrete_are(F.T, np.eye(3, 1), np.diag([0, 0, value]), [[variance]])
            for value in q
        ]
    )
    steady = prior[:, :, 0] / (prior[:, 0, 0, None] + variance)
    gains = np.vstack([fixed, steady, steady, steady])
    # Dynamic and adaptive start near rest with uncertain acceleration.
    cov = np.tile(np.diag([variance, 0.01, (0.1 * trace.scale) ** 2]), (2 * m, 1, 1))
    x = np.zeros_like(gains)
    n = len(trace.angle)
    states = np.empty((n, len(x), 3))
    history = np.empty((n, 3 * m, 3, 3))
    walks = np.tile(q, (n, 3))
    multiplier = np.ones(m)
    u = trace.current.copy()
    if hide:
        u[n // 2 : n // 2 + 300] -= 0.05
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
            multiplier * np.exp(0.01 * (np.minimum(nis, 9) - 1)), 0.1, 100
        )
    return Replay(states, history, walks, variance)


def errors(trace, states, horizon):
    """Condition on measured future input, never on future encoder values."""
    h = horizon
    weights = np.arange(h) + 0.5
    displacement = np.convolve(trace.current[1:], weights, "valid") * trace.scale
    predicted = states[:-h] @ [1, h, h * h * 0.5]
    return (trace.angle[h:] - displacement)[:, None] - predicted


def choose(trace, run):
    scores = sum(
        np.mean(errors(trace, run.states, h)[200:] ** 2, axis=0) / h**2
        for h in (10, 25, 50)
    )
    starts = [0, len(HZ), len(HZ) + len(WALKS), len(HZ) + 2 * len(WALKS), len(scores)]
    return [8] + [int(a + scores[a:b].argmin()) for a, b in itertools.pairwise(starts)]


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
    segment = quiet(train)
    variance = max(1 / 12, float(np.var(train.angle[segment]))) if segment else 1 / 12
    chosen = choose(train, replay(train, variance))
    run = replay(test, variance)
    hidden = replay(test, variance, True)
    n = len(test.angle)
    ma = 1000 / test.scale
    response = (
        hidden.states[n // 2 : n // 2 + 300, :, 2]
        - run.states[n // 2 : n // 2 + 300, :, 2]
    ) * ma
    segment = quiet(test)
    noise = np.std(run.states[segment, :, 2], axis=0) * ma if segment else None
    points = []
    for j, series in enumerate(response.T):
        crossings = np.flatnonzero(series >= 45)
        points.append(
            {
                "delay": int(crossings[0] + 1) if crossings.size else None,
                "noise": float(noise[j]) if segment else None,
                "tuning": f"{HZ[j]} Hz"
                if j < len(HZ)
                else f"{WALKS[(j - len(HZ)) % len(WALKS)]:.3g} mA",
                "family": 1 if j < len(HZ) else 2 + (j - len(HZ)) // len(WALKS),
            }
        )
    selected = run.states[:, chosen]
    cols = np.array(chosen[2:]) - len(HZ)
    prediction, coverage = [], []
    for h in HORIZONS:
        err = errors(test, selected, h)[200:]
        prediction.append((rms(err) * RAD * 180 / np.pi).tolist())
        sd = np.sqrt(forecast(run, cols, h)[200:])
        coverage.append(
            [np.mean(abs(err[:, 2:]) <= z * sd, axis=0).tolist() for z in (1, 2, 3)]
        )
    rpm = RAD * 60000 / (2 * np.pi)
    bands = np.sqrt(run.covariance[:, cols, 2, 2]) * ma
    return {
        "points": points,
        "chosen": chosen,
        "names": FAMILIES,
        "horizons": HORIZONS,
        "prediction": prediction,
        "coverage": coverage,
        "gain": test.gain,
        "sigma": variance**0.5,
        "learned": quiet(train) is not None,
        "quiet": segment.start if segment else None,
        "velocity": (selected[:, :, 1] * rpm).round(5).tolist(),
        "disturbance": (selected[:, :, 2] * ma).round(4).tolist(),
        "bands": bands.round(4).tolist(),
        "response": response[:, chosen].round(4).tolist(),
    }


@lru_cache(maxsize=1)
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
    if not 0.1 <= gain <= 1000:
        raise ValueError("Enter a common gain from 0.1 to 1000 rad/s²/A.")
    return analyze(*(decode(items[key], gain) for key in keys))
