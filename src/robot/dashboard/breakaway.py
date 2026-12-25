"""Current that first moves a resting shaft, from 1 kHz records."""

import math

import numpy as np

from robot.dashboard import recording
from robot.dashboard.motor_policy import TICKS_MS

# Windows in motion samples (ms).
REST = 30
CONFIRM = 30
REPEATS = 3  # unit: starts each way before the spread means anything
LIMITING = 1 | 2 | 8 | 16  # unit: every constraint flag but the slew limit
SCATTER = 0.25  # unit: held-out error over the median that is worth a note


def onset(counts, current, clean):
    """When and how a run started, or None for chatter and rolling starts."""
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
    if np.any(np.diff(counts[i : end + 1 : CONFIRM]) * direction < 5):
        return None
    # Backtrack to the last visit to the resting encoder count. A few ms
    # of acceleration can precede even the first resolvable encoder step.
    baseline = np.median(counts[:REST])
    quiet = np.flatnonzero(direction * (counts[:i] - baseline) <= 0)
    if not len(quiet):
        return None
    start = int(quiet[-1]) + 1
    if start < REST or not clean[start - REST : start].all():
        return None
    amps = direction * current[start - REST : start - 5]
    peak = np.max(np.convolve(amps, np.ones(5) / 5, mode="valid"))
    return {"ms": start, "direction": direction, "ma": float(peak * 1000)}


def clean(records, limits):
    """Milliseconds without limiting or a neighbor that never arrived."""
    good = (records["flags"] & LIMITING == 0) & (
        records["headroom"] * 1000 >= limits["min_headroom_mv"]
    )
    near = recording.steps(records) == TICKS_MS
    good[1:] &= near
    good[:-1] &= near
    return good


def starts(log, runs, limits):
    """Onsets by run. Most runs have none, which is not an error."""
    found = {}
    for run in runs:
        records = log.records(run["id"])
        if records is None or not len(records):
            continue
        counts = records["counts"].astype(np.int64)
        current = records["q"].astype(float)
        if start := onset(counts - counts[0], current, clean(records, limits)):
            found[run["id"]] = start
    return found


def summary(values):
    if not values:
        return {"count": 0}
    low, mid, high = np.percentile(values, [25, 50, 75])
    result = {
        "count": len(values),
        "median": float(mid),
        "q1": float(low),
        "q3": float(high),
    }
    if len(values) > 1:
        # Each start against the median of the others in its direction.
        others = [np.median(values[:i] + values[i + 1 :]) for i in range(len(values))]
        result["error"] = float(np.mean(np.abs(np.subtract(values, others))))
    return result


def report(found, motions, at):
    """Subtract the fitted gravity and bias at each start. `at` gives a run's terms."""
    rows = []
    for m in motions:
        if start := found.get(m.key):
            p = at(m)
            angle = m.start - math.radians(p["down_deg"])
            load = p["gravity_nm"] * math.sin(angle) + p["bias_nm"]
            ma = start["ma"] - start["direction"] * 1000 * load / p["nm_a"]
            rows.append({"key": m.key, **start, "ma": ma})
    sides = [summary([r["ma"] for r in rows if r["direction"] == d]) for d in (1, -1)]
    notes = []
    if any(side["count"] < REPEATS for side in sides):
        notes.append(f"Fewer than {REPEATS} starts from rest in a direction.")
    if any(s["count"] > 1 and s["error"] > SCATTER * abs(s["median"]) for s in sides):
        notes.append("Starts vary by over 25%. Check rest, preload and gearbox play.")
    return {"runs": rows, "forward": sides[0], "reverse": sides[1], "notes": notes}
