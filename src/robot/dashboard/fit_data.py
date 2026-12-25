"""Turn motor recordings into SI signals, masking samples a fit cannot use."""

import math
from dataclasses import dataclass, field

import numpy as np
from scipy.ndimage import gaussian_filter1d

from robot.dashboard import hardware, motor_fields, recording
from robot.dashboard.motor_policy import TICKS_MS, TICKS_S
from robot.firmware_limits import OUTPUT_COUNTS
from robot.xdrive import require

MODES = tuple(mode.wire for mode in motor_fields.MODES.values())
# Below this, static friction can hold any current and nothing predicts it.
MOVING = 0.1 * math.tau / 60
LIMITED = 10  # unit: constraint flags for voltage or thermal limiting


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


def reference(run, rows):
    """Encoder session and its count after offsets, before the first drive step."""
    frame = run["settings"].get("encoder_frame")
    if not frame:
        return run["id"], 0
    origins = {(s.get("epoch"), s.get("origin")) for s in rows}
    require(len(origins) == 1, "Encoder continuity lost during recording.")
    epoch, origin = origins.pop()
    require(
        type(origin) is int and type(epoch) is int and frame.endswith(f".{epoch}"),
        "Missing or inconsistent shaft reference. Record again.",
    )
    return frame, origin


def signals(run, rows, records, origin):
    """Times, angle since the start, current, headroom and flags, then the
    step between samples and the longest one without a gap."""
    if records is not None and len(records):
        return (
            recording.seconds(records),
            (records["counts"].astype(np.int64) - origin) * math.tau / OUTPUT_COUNTS,
            records["q"].astype(float),
            records["headroom"] * 1000,
            records["flags"],
            TICKS_MS / TICKS_S,
            TICKS_MS / TICKS_S,
        )
    # A run from before the board streamed every millisecond.
    ticks = np.array([s["tick"] for s in rows], dtype=np.int64)
    return (
        np.r_[0, np.cumsum(np.diff(ticks) % 2**32)] / TICKS_S,
        np.unwrap(np.deg2rad([s["position"] / 1000 for s in rows])),
        np.array([s["q"] for s in rows]) / 1000,
        np.array([s["headroom_mv"] for s in rows]),
        np.array([s["constraints"] for s in rows]),
        1 / run["poll_hz"],
        run["gap_ticks"] / TICKS_S,
    )


def smooth(run, rows, records, origin, limits):
    """Motion and current on an even grid at the report rate, filtered at the
    rate they came in. Bad samples cost their surroundings only."""
    require(len(rows) > 1, "No driven motion.")
    times, angle, amps, headroom, flags, step, longest = signals(
        run, rows, records, origin
    )
    stride = max(1, round(1 / run["poll_hz"] / step))
    fine = np.arange(0, times[-1], step)
    require(len(fine) > stride, "No driven motion.")
    sigma = limits["window_ms"] / 1000 / step / 2
    x, current = (
        gaussian_filter1d(np.interp(fine, times, y), sigma) for y in (angle, amps)
    )
    v = np.gradient(x, step)
    x, v, accel, current = (y[::stride] for y in (x, v, np.gradient(v, step), current))
    dt = stride * step
    use = np.ones(len(x), bool)
    # As far as a bad sample reaches through the smoother.
    pad = math.ceil(3 * sigma / stride) + 1

    def drop(start, end):
        use[max(0, int(start / dt) - pad) : int(end / dt) + pad + 1] = False

    notes = []
    for i in np.flatnonzero(np.diff(times) > longest * (1 + 1e-9)):
        drop(times[i], times[i + 1])
        notes = ["Missing reports."]
    low = headroom < limits["min_headroom_mv"]
    for time in times[(flags & LIMITED != 0) | low]:
        drop(time, time)
    use[:pad] = use[len(use) - pad :] = False
    # Validation must not share raw samples with training, including the
    # Gaussian's full four-sigma support and the two numerical derivatives.
    gap = 2 * math.ceil((4 * sigma + 2) / stride)
    return x, v, accel, current, dt, use, gap, notes


def motion(run, schema, records=None):
    cfg = run["settings"]
    require(cfg["mode"] in MODES, "This control type is retired.")
    rows = [s for s in run["samples"] if s["state"] == "drive"]
    frame, origin = reference(run, rows)
    start = math.remainder(origin, OUTPUT_COUNTS) * math.tau / OUTPUT_COUNTS
    limits = schema["identification"]["mechanical"]
    x, v, accel, current, dt, use, gap, notes = smooth(
        run, rows, records, origin, limits
    )
    use &= abs(v) >= MOVING
    require(np.sum(use) * dt >= 1, "Under one second of usable motion.")
    return Motion(
        run["id"],
        frame,
        start,
        dt,
        x + start,
        v,
        accel,
        current,
        use,
        gap,
        notes,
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
    setups = [run["hardware"] for run in runs]
    require(
        all(hardware.same_load(s, setups[0]) for s in setups),
        "These runs were recorded with different loads. Fit one load at a time.",
    )
    for run in runs:
        try:
            found[run["id"]] = motion(run, schema, log.records(run["id"]))
        except ValueError as exc:
            skipped.append({"key": run["id"], "reason": str(exc)})
    motions, tests = ([found[k] for k in part if k in found] for part in (train, test))
    require(motions, f"No usable training run. {skipped and skipped[0]['reason']}")
    require(tests or not test, "No usable validation run.")
    return runs, motions, tests, basis(setups[0], schema["hardware"]), skipped
