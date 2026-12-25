"""Turn complete motor recordings into SI signals in a shared shaft frame."""

import math
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import gaussian_filter1d

from robot.dashboard import hardware, pendulum_fit
from robot.dashboard.motor_policy import TICKS_S
from robot.firmware_limits import OUTPUT_COUNTS
from robot.xdrive import require


@dataclass
class Motion:
    key: str
    frame: str | None
    dt: float
    x: np.ndarray
    v: np.ndarray
    accel: np.ndarray
    current: np.ndarray
    train: np.ndarray
    test: np.ndarray


def reference(run, rows):
    """Firmware snapshots the count after offsets, before the first drive step."""
    frame = run["settings"].get("encoder_frame")
    if not frame:
        return None, 0.0
    origins = {(s.get("epoch"), s.get("origin")) for s in rows}
    require(len(origins) == 1, "Encoder continuity lost during recording.")
    epoch, origin = origins.pop()
    require(
        type(origin) is int and type(epoch) is int and frame.endswith(f".{epoch}"),
        "Missing or inconsistent shaft reference. Record again.",
    )
    return frame, math.remainder(origin, OUTPUT_COUNTS) * math.tau / OUTPUT_COUNTS


def motion(run, schema, *, validation, split):
    cfg = run["settings"]
    mode = cfg["mode"]
    require(
        mode in (1, 2, 6, 8) and cfg.get("experiment") is None,
        "Choose velocity, position, oscillation or Learn links recordings.",
    )
    require(not run.get("gaps"), "Recording has telemetry gaps.")
    rows = [s for s in run["samples"] if s["state"] == "drive"]
    frame, start = reference(run, rows)
    if mode == 8:
        x, current, hz, limited = pendulum_fit.decode(
            run, pendulum_fit.recorded(run, schema)
        )
        require(not limited, "Limited Learn links sweep. Reduce drive demand.")
        dt = 1 / hz
        # Anti-alias both signals before reducing the high-rate trace.
        stride = max(1, hz // 200)
        x, current = (gaussian_filter1d(y, 0.016 * hz)[::stride] for y in (x, current))
        dt *= stride
    else:
        require(
            run["outcome"] == "Idle"
            and len(rows) >= schema["gravity"]["fit"]["min_samples"],
            "Use a completed motion recording with enough drive samples.",
        )
        limits = schema["identification"]["mechanical"]
        require(
            not any(
                s["warnings"] & 64
                or s["constraints"] & 10
                or abs(s["d"]) > limits["max_d_ma"]
                or s["headroom_mv"] < limits["min_headroom_mv"]
                for s in rows
            ),
            "Voltage, current or tracking limit during motion. Repeat at lower demand.",
        )
        ticks = np.array([s["tick"] for s in rows], dtype=np.int64)
        gaps = np.diff(ticks) % 2**32
        require(
            np.all((gaps > 0) & (gaps <= run["gap_ticks"])),
            "Missing telemetry in drive.",
        )
        times = np.r_[0, np.cumsum(gaps)] / TICKS_S
        dt = 1 / run["poll_hz"]
        grid = np.arange(0, times[-1], dt)
        angle = np.unwrap(np.deg2rad([s["position"] / 1000 for s in rows]))
        amps = np.array([s["q"] for s in rows]) / 1000
        sigma = limits["window_ms"] / 1000 / dt / 2
        x, current = (
            gaussian_filter1d(np.interp(grid, times, y), sigma) for y in (angle, amps)
        )
    require(len(x) > 1 and np.ptp(x) > 0, "No measured shaft motion.")
    x = x + start
    v = np.gradient(x, dt)
    accel = np.gradient(v, dt)
    # Leave a gap between training and validation wider than the smoother.
    margin = max(2, math.ceil((0.08 if mode == 8 else 4 * sigma * dt) / dt))
    cut = int(0.75 * len(x)) if split else len(x)
    index = np.arange(len(x))
    use = (index >= margin) & (index < len(x) - margin)
    train = use & (index < cut - margin) & (not validation)
    test = use & ((index >= cut + margin) | validation)
    require(
        (validation or train.any()) and (not (split or validation) or test.any()),
        "Recording too short for independent prediction. Use a longer run.",
    )
    return Motion(run["id"], frame, dt, x, v, accel, current, train, test)


def setup(run, schema):
    """The hardware this run was recorded with, never today's by default."""
    if run.get("hardware"):
        return run["hardware"]
    require(
        run["settings"]["mode"] == 8,
        "Assign the hardware of this run in Recent runs first.",
    )
    return hardware.legacy(
        {"values": pendulum_fit.recorded(run, schema), "measured": []}
    )


def select(log, schema, request):
    train, test = request.get("train"), request.get("test")
    require(
        isinstance(train, list) and train and isinstance(test, list),
        "Select training runs.",
    )
    ids = train + test
    require(
        all(isinstance(k, str) for k in ids)
        and len(ids) == len(set(ids)) <= schema["history"]["max_fit_runs"],
        "Use distinct runs within the history fit limit.",
    )
    motions, setups = [], []
    for key in ids:
        runs = log.read(key)["runs"]
        require(len(runs) == 1, "Recording no longer available.")
        setups.append(setup(runs[0], schema))
        motions.append(motion(runs[0], schema, validation=key in test, split=not test))
    if len(motions) > 1:
        require(
            motions[0].frame and len({m.frame for m in motions}) == 1,
            "Select runs from one uninterrupted encoder session. Legacy runs can only be fitted alone.",
        )
    first = setups[0]
    require(
        all(
            (s["kind"], s["values"]) == (first["kind"], first["values"]) for s in setups
        ),
        "Select runs recorded on the same hardware.",
    )
    return motions, first
