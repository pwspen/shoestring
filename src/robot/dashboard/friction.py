"""Read-only friction identification and whole-run cross-validation."""

import itertools

import numpy as np
from scipy.optimize import nnls

from robot.dashboard import friction_trace as trace
from robot.xdrive import require

EDGES = (trace.MIN_RPM, 1, 2, 4, 8, trace.MAX_RPM)
KNEE_RPM = 2
MODELS = ("recorded", "sliding", "low")


def spread(values):
    if not len(values):
        return None
    lo, mid, hi = np.percentile(values, [25, 50, 75])
    return {
        "count": len(values),
        "median": float(mid),
        "q1": float(lo),
        "q3": float(hi),
    }


def starts(sweeps, direction):
    values = [
        s.onset["ma"] for s in sweeps if s.onset and s.onset["direction"] == direction
    ]
    result = spread(values)
    if len(values) >= 2:
        result["error"] = float(
            np.mean(
                [
                    abs(x - np.median(values[:i] + values[i + 1 :]))
                    for i, x in enumerate(values)
                ]
            )
        )
    return result


def observations(s):
    # One vote per speed band, direction and run. A slow pass otherwise
    # dominates a fast one just by spending longer in a bin.
    rows = []
    for direction in (-1, 1):
        speed = s.speed * direction
        for i, (lo, hi) in enumerate(itertools.pairwise(EDGES)):
            mask = (speed >= lo) & (speed < hi)
            if mask.any():
                rows.append(
                    (i, direction * np.median(speed[mask]), np.median(s.drag[mask]))
                )
    return np.asarray(rows).reshape(-1, 3)


def features(speed, transition):
    speed = np.abs(speed)
    moving = np.tanh(speed * trace.RPM / transition)
    return np.column_stack((moving, speed, moving * np.exp(-((speed / KNEE_RPM) ** 2))))


def enough(rows):
    # Each training fold must distinguish speed from direction and span
    # the knee. A single fast run cannot calibrate low-speed friction.
    return len(np.unique(rows[:, 0])) >= 3 and all(
        np.any((speed >= trace.MIN_RPM) & (speed < KNEE_RPM)) and np.any(speed >= 4)
        for speed in (rows[:, 1], -rows[:, 1])
    )


def models(rows, rig):
    x = features(rows[:, 1], rig["transition_rad_s"])
    y = rows[:, 2]
    return {
        "recorded": np.array([1000 * rig["drag_nm"] / rig["nm_a"], 0, 0]),
        "sliding": np.r_[nnls(x[:, :2], y)[0], 0],
        "low": nnls(x, y)[0],
    }


def validate(groups, rig):
    """Every prediction is made without that recording, including its starts."""
    errors = {name: [] for name in MODELS}
    per_run = []
    for index, test in enumerate(groups):
        train = np.vstack(groups[:index] + groups[index + 1 :])
        if not enough(train):
            return None, []
        x = features(test[:, 1], rig["transition_rad_s"])
        scores = {}
        for name, coef in models(train, rig).items():
            diff = x @ coef - test[:, 2]
            if len(diff):
                mse = float(np.mean(diff**2))
                errors[name].append(mse)
                scores[name] = mse**0.5
        per_run.append(scores)
    return {k: float(np.sqrt(np.mean(v))) for k, v in errors.items()}, per_run


def report(sweeps, rig):
    groups = [observations(s) for s in sweeps]
    rows = np.vstack(groups)
    runs = [
        {
            "id": s.key,
            "angle": s.start_deg,
            "marked": s.marked,
            "onset": s.onset,
            "excluded": s.excluded,
            "windows": len(s.speed),
        }
        for s in sweeps
    ]
    result = {
        "runs": runs,
        "points": rows[:, 1:].tolist(),
        "starts": [starts(sweeps, d) for d in (1, -1)],
        "bands": [
            {"lo": lo, "hi": hi, "observed": spread(rows[rows[:, 0] == i, 2])}
            for i, (lo, hi) in enumerate(itertools.pairwise(EDGES))
        ],
        "notes": [],
    }
    notes = result["notes"]
    if not all(s.marked for s in sweeps):
        notes.append(
            "Hanging zero is assumed in some runs. Mark hanging before collecting calibration data."
        )
    if np.ptp([s.start_deg for s in sweeps]) > trace.START_DEG:
        notes.append("Starting angles differ by over 5°. Repeat from the same pose.")
    if any(not part or part["count"] < 3 for part in result["starts"]):
        notes.append(
            "Need three clean starts from rest in each direction for repeatable breakaway estimates."
        )
    elif any(part["error"] > 0.25 * part["median"] for part in result["starts"]):
        notes.append(
            "Held-out breakaway error exceeds 25% of the median. Check rest, preload and repeatability."
        )
    if any(not len(group) for group in groups):
        notes.append(
            "Some runs have no usable sliding windows and cannot test the sliding model."
        )
    if not enough(rows):
        notes.append(
            "Need sliding below 2 rpm and at or above 4 rpm in both directions, across at least three bands."
        )
        return result
    fits = models(rows, rig)
    scores, per_run = validate(groups, rig) if len(sweeps) > 1 else (None, [])
    if scores:
        result["scores"] = scores
        for run, held in zip(runs, per_run, strict=True):
            run["errors"] = held
    else:
        notes.append(
            "Repeat both directions so each held-out run leaves enough training coverage."
        )
    # Prefer the simpler curve unless the extra term cuts prediction error
    # by at least 10%. These comparisons screen evidence, never change gains.
    candidate = (
        "low" if scores and scores["low"] < 0.9 * scores["sliding"] else "sliding"
    )
    if scores and scores[candidate] >= 0.9 * scores["recorded"]:
        notes.append(
            "The candidate did not reduce held-out error by 10% versus recorded drag."
        )
    if scores and scores[candidate] >= np.median(np.abs(rows[:, 2])):
        notes.append(
            "Prediction error is as large as typical measured drag. Check the load model."
        )
    result["candidate"] = candidate
    result["coefficients"] = {k: v.tolist() for k, v in fits.items()}
    result["transition"] = rig["transition_rad_s"]
    result["knee"] = KNEE_RPM
    # Compare curves only over the observed speed range.
    speed = np.abs(rows[:, 1])
    grid = np.linspace(min(speed), max(speed), 100)
    x = features(grid, rig["transition_rad_s"])
    result["curves"] = np.column_stack(
        (grid, x @ fits["recorded"], x @ fits[candidate])
    ).tolist()
    for band in result["bands"]:
        if not band["observed"]:
            continue
        speed = (band["lo"] + band["hi"]) / 2
        x = features(np.array([speed]), rig["transition_rad_s"])[0]
        band["predicted"] = {k: float(x @ coef) for k, coef in fits.items()}
    return result


def analyze(log, keys, schema):
    require(
        2 <= len(keys) <= schema["history"]["max_fit_runs"]
        and len(set(keys)) == len(keys),
        "Select at least two distinct recordings within the fit budget.",
    )
    captures = {item["id"]: item for item in log.motion_traces(keys)}
    sweeps = []
    installation = None
    for key in keys:
        found = log.read(key)["runs"]
        require(
            len(found) == 1 and key in captures,
            "Each run needs a saved 1 kHz motion trace. Wait for download or choose another run.",
        )
        run = found[0]
        try:
            sweep = trace.extract(
                run, captures[key], schema["identification"]["mechanical"]
            )
        except ValueError as exc:
            raise ValueError(f"Run {run.get('run', key)} · {exc}") from exc
        setup = run["hardware"]
        identity = (setup["kind"], setup["values"], run["settings"]["encoder_frame"])
        require(
            installation is None or installation == identity,
            "Select the same recorded hardware and uninterrupted encoder session.",
        )
        installation = identity
        sweeps.append(sweep)
    return report(sweeps, installation[1])
