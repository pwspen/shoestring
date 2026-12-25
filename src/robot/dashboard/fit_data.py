"""Turn motor recordings into SI signals, masking samples a fit cannot use."""

import math
from dataclasses import dataclass, field

import numpy as np
from scipy.ndimage import gaussian_filter1d

from robot.dashboard import hardware, pendulum_fit
from robot.dashboard.motor_policy import TICKS_S
from robot.firmware_limits import OUTPUT_COUNTS
from robot.xdrive import require

# The current test never turns the shaft and Balance starts upright.
MODES = (0, 1, 2, 3, 6, 8)
# Below this, static friction can hold any current and nothing predicts it.
MOVING = 0.1 * math.tau / 60


@dataclass
class Motion:
    key: str
    frame: str  # encoder session, or the run itself when it recorded none
    start: float
    dt: float
    x: np.ndarray
    v: np.ndarray
    accel: np.ndarray
    current: np.ndarray
    use: np.ndarray
    gap: int  # unit: samples to leave between training and validation
    notes: list = field(default_factory=list)
    links: dict = field(default_factory=dict)


def reference(run, rows):
    """Firmware snapshots the count after offsets, before the first drive step."""
    frame = run["settings"].get("encoder_frame")
    if not frame:
        return run["id"], 0.0
    origins = {(s.get("epoch"), s.get("origin")) for s in rows}
    require(len(origins) == 1, "Encoder continuity lost during recording.")
    epoch, origin = origins.pop()
    require(
        type(origin) is int and type(epoch) is int and frame.endswith(f".{epoch}"),
        "Missing or inconsistent shaft reference. Record again.",
    )
    return frame, math.remainder(origin, OUTPUT_COUNTS) * math.tau / OUTPUT_COUNTS


def sweep(run, schema):
    """A Learn links trace, reduced to about 200 Hz."""
    x, current, hz, limited = pendulum_fit.decode(
        run, pendulum_fit.recorded(run, schema)
    )
    stride = max(1, hz // 200)
    # Anti-alias both signals before reducing the high-rate trace.
    x, current = (gaussian_filter1d(y, 0.016 * hz)[::stride] for y in (x, current))
    dt = stride / hz
    notes = ["Voltage, current or thermal limiting."] if limited else []
    return x, current, dt, np.ones(len(x), bool), math.ceil(0.08 / dt), notes


def reports(run, rows, limits):
    """Telemetry on an even grid. Bad reports cost their surroundings only."""
    require(len(rows) > 1, "No driven motion.")
    ticks = np.array([s["tick"] for s in rows], dtype=np.int64)
    gaps = np.diff(ticks) % 2**32
    times = np.r_[0, np.cumsum(gaps)] / TICKS_S
    dt = 1 / run["poll_hz"]
    grid = np.arange(0, times[-1], dt)
    require(len(grid) > 1, "No driven motion.")
    sigma = limits["window_ms"] / 1000 / dt / 2
    angle = np.unwrap(np.deg2rad([s["position"] / 1000 for s in rows]))
    amps = np.array([s["q"] for s in rows]) / 1000
    x, current = (
        gaussian_filter1d(np.interp(grid, times, y), sigma) for y in (angle, amps)
    )
    use = np.ones(len(grid), bool)
    # As far as a bad report reaches through the smoother.
    pad = math.ceil(3 * sigma) + 1

    def drop(start, end):
        use[max(0, int(start / dt) - pad) : int(end / dt) + pad + 1] = False

    notes = []
    for i in np.flatnonzero(gaps > run["gap_ticks"]):
        drop(times[i], times[i + 1])
        notes = ["Missing reports."]
    for time, s in zip(times, rows, strict=True):
        if s["constraints"] & 10 or s["headroom_mv"] < limits["min_headroom_mv"]:
            drop(time, time)
    return x, current, dt, use, pad, notes


def motion(run, schema):
    cfg = run["settings"]
    require(cfg["mode"] in MODES, "This control type has no motion to fit.")
    require(
        cfg.get("experiment") is None, "Playground runs add artificial disturbances."
    )
    rows = [s for s in run["samples"] if s["state"] == "drive"]
    frame, start = reference(run, rows)
    if cfg["mode"] == 8:
        x, current, dt, use, pad, notes = sweep(run, schema)
    else:
        limits = schema["identification"]["mechanical"]
        x, current, dt, use, pad, notes = reports(run, rows, limits)
    use[:pad] = use[len(use) - pad :] = False
    x = x + start
    v = np.gradient(x, dt)
    use &= abs(v) >= MOVING
    require(np.sum(use) * dt >= 1, "Under one second of usable motion.")
    return Motion(
        run["id"],
        frame,
        start,
        dt,
        x,
        v,
        np.gradient(v, dt),
        current,
        use,
        2 * pad,
        notes,
    )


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


def basis(recorded, current):
    """Start from today's estimates when the installed load is the same one."""
    if hardware.same_load(recorded, current):
        return hardware.snapshot(current)
    return recorded


def select(log, schema, request):
    train, test = request.get("train"), request.get("test")
    require(
        isinstance(train, list) and train and isinstance(test, list),
        "Select training runs.",
    )
    ids = train + test
    require(
        all(isinstance(k, str) for k in ids)
        and len(ids) == len(set(ids)) <= schema["history"]["max_runs"],
        "Select each saved run once.",
    )
    runs, found, skipped = [], {}, []
    for key in ids:
        matches = log.read(key)["runs"]
        require(len(matches) == 1, "Recording no longer available.")
        runs.append(matches[0])
    setups = [setup(run, schema) for run in runs]
    require(
        all(hardware.same_load(s, setups[0]) for s in setups),
        "These runs were recorded with different loads. Fit one load at a time.",
    )
    for run in runs:
        try:
            found[run["id"]] = motion(run, schema)
        except ValueError as exc:
            skipped.append({"key": run["id"], "reason": str(exc)})
    motions, tests = ([found[k] for k in part if k in found] for part in (train, test))
    require(motions, f"No usable training run. {skipped and skipped[0]['reason']}")
    require(tests or not test, "No usable validation run.")
    return runs, motions, tests, basis(setups[0], schema["hardware"]), skipped
