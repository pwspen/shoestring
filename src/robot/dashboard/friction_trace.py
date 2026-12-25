"""Extract starts and sliding observations from saved 1 kHz motion captures."""

import math
from dataclasses import dataclass
from types import SimpleNamespace

import numpy as np
from scipy.ndimage import gaussian_filter1d, uniform_filter1d

from robot.dashboard import fit_data, fit_models, hardware, observer
from robot.dashboard.motor_policy import TICKS_S
from robot.xdrive import require

RPM = math.tau / 60
DT = 0.001
# Analysis windows in motion samples (ms), independent of drive limits.
REST = 30
CONFIRM = 30
SMOOTH = 20
BLOCK = 50
START_DEG = 5
ARC_DEG = 30
MIN_RPM = 0.5
MAX_RPM = 12


@dataclass
class Sweep:
    key: str
    start_deg: float
    marked: bool
    excluded: int
    onset: dict | None
    speed: np.ndarray
    drag: np.ndarray


def breakaway(counts, current, clean, load):
    """One independent start per run. Reject chatter and starts already moving."""
    # Allow two counts of encoder dither around the starting position.
    away = np.flatnonzero(np.abs(counts) > 2)
    if not len(away):
        return None
    i = int(away[0])
    end = i + 2 * CONFIRM
    if i < REST or end >= len(counts) or not clean[i - REST : end + 1].all():
        return None
    direction = int(np.sign(counts[i]))
    # Each half of the confirmation window must make forward progress.
    steps = np.diff(counts[i : end + 1 : CONFIRM]) * direction
    if np.any(steps < 5):
        return None
    # Backtrack to the last visit to the resting encoder count. A few ms
    # of acceleration can precede even the first resolvable encoder step.
    baseline = np.median(counts[:REST])
    quiet = np.flatnonzero(direction * (counts[:i] - baseline) <= 0)
    if not len(quiet):
        return None
    onset = int(quiet[-1]) + 1
    if onset < REST or not clean[onset - REST : onset].all():
        return None
    amps = direction * (current[onset - REST : onset - 5] - load)
    peak = np.max(np.convolve(amps, np.ones(5) / 5, mode="valid"))
    if peak <= 0:
        return None
    return {"ms": onset, "direction": direction, "ma": float(peak * 1000)}


def quality(rows, run, size, limits):
    # The first drive report can trail trace start by one polling interval.
    # Pad on both sides for the smoother and that timing uncertainty.
    ticks = np.array([s["tick"] for s in rows], dtype=np.int64)
    times = ((ticks - ticks[0]) % 2**32) / TICKS_S / DT
    gap = run["gap_ticks"] / TICKS_S / DT
    require(
        np.all((np.diff(times) > 0) & (np.diff(times) <= gap + 1e-6))
        and times[-1] + 2 * gap >= size - 1,
        "Missing drive reports for the motion trace.",
    )
    clean = np.ones(size, dtype=bool)
    excluded = 0
    for t, s in zip(times, rows, strict=True):
        if t > size + gap:
            break
        if (
            s["warnings"]
            or s["constraints"] & (1 | 2 | 8 | 16)
            or abs(s["d"]) > limits["max_d_ma"]
            or s["headroom_mv"] < limits["min_headroom_mv"]
        ):
            excluded += 1
            pad = 4 * SMOOTH + math.ceil(gap)
            clean[max(0, int(t) - pad) : int(t) + pad + 1] = False
    return clean, excluded


def extract(run, item, limits):
    cfg, setup = run["settings"], run["hardware"]
    require(
        run["outcome"] == "Idle" and not run["gaps"], "Choose complete, gap-free runs."
    )
    require(
        cfg["mode"] in (0, 1, 2, 6) and cfg.get("experiment") is None,
        "Use ordinary torque, velocity or position sweeps.",
    )
    require(setup and not setup.get("assigned"), "Use the recorded installation.")
    rows = [s for s in run["samples"] if s["state"] == "drive"]
    require(rows and cfg.get("encoder_frame"), "Missing drive or encoder reference.")
    fit_data.reference(run, rows)
    trace = observer.decode(item, item["gain"])
    clean, excluded = quality(rows, run, len(trace.angle), limits)
    kind, values = setup["kind"], setup["values"]
    linked = kind == hardware.PENDULUM
    start = 0.0
    marked = kind == "motor" or all(s.get("pose_marked") for s in rows)
    if kind != "motor":
        first = rows[0]
        require(first.get("shaft_mdeg") is not None, "Missing recorded shaft angle.")
        start = math.remainder((first["shaft_mdeg"] - first["position"]) / 1000, 360)
        require(abs(start) <= START_DEG, "Start within 5° of hanging down.")
        if linked:
            upper = first.get("link_mdeg")
            require(
                upper is not None
                and abs(math.remainder(upper / 1000, 360)) <= START_DEG,
                "Let the upper link settle at hanging before starting.",
            )
    p = {k: spec[1] for k, spec in fit_models.parameters(kind, values).items()}
    origin = math.radians(start)
    load = (p["gravity_nm"] * math.sin(origin) + p["bias_nm"]) / p["nm_a"]
    onset = breakaway(trace.angle, trace.current, clean, load)

    # Remove the same inverse dynamics as Compare models, with friction
    # switched off. The passive link starts at rest under its hinge.
    x = gaussian_filter1d(trace.angle * observer.RAD, SMOOTH) + origin
    v = np.gradient(x, DT)
    motion = SimpleNamespace(x=x, v=v, accel=np.gradient(v, DT), dt=DT)
    base = fit_models.prediction(
        "nonlinear" if linked else "rigid", motion, p | {"drag_nm": 0}
    )
    residual = (gaussian_filter1d(trace.current, SMOOTH) - base) * 1000
    # Use measured direction throughout a block, excluding stalls, reversals
    # and fast motion. Filter edges cannot support an acceleration estimate.
    rpm = v / RPM
    usable = clean & (np.abs(rpm) >= MIN_RPM) & (np.abs(rpm) < MAX_RPM)
    if kind != "motor":
        usable &= np.abs(x) <= math.radians(ARC_DEG)
    short_speed = uniform_filter1d(np.gradient(trace.angle * observer.RAD, DT), 10)
    usable &= short_speed * v > 0
    speed, drag = [], []
    for i in range(4 * SMOOTH, len(v) - 4 * SMOOTH - BLOCK + 1, BLOCK):
        sl = slice(i, i + BLOCK)
        if usable[sl].all() and np.all(v[sl] * v[i] > 0):
            speed.append(np.mean(rpm[sl]))
            drag.append(np.sign(v[i]) * np.mean(residual[sl]))
    return Sweep(
        run["id"], start, marked, excluded, onset, np.array(speed), np.array(drag)
    )
