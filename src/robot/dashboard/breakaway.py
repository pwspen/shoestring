"""Current that first moves a resting shaft, from saved 1 kHz captures."""

import itertools
import math

import numpy as np

from robot import firmware_limits
from robot.dashboard.motor_policy import TICKS_MS
from robot.xdrive import require

# Windows in motion samples (ms).
REST = 30
CONFIRM = 30
REPEATS = 3  # unit: starts each way before the spread means anything
SCATTER = 0.25  # unit: held-out error over the median that is worth a note


def decode(words):
    """Shaft counts since the start and mean amps, each millisecond."""
    words = np.asarray(words, dtype=np.int64)
    counts = ((words + 256) & 511) - 256
    sums = words.astype(np.int32) >> 9
    lim = firmware_limits.load()
    require(
        0 < len(words) <= lim["trace"]["samples"]
        and np.all(abs(counts) < firmware_limits.window_counts())
        and np.all(abs(sums) <= lim["protection"]["max_current_ma"] * TICKS_MS),
        "Invalid motion trace.",
    )
    return counts.cumsum(), sums / (TICKS_MS * 1000.0)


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


def covered(run, size, limits):
    """Milliseconds between two consecutive reports without limiting."""
    clean = np.zeros(size, dtype=bool)
    rows = [s for s in run["samples"] if s["state"] == "drive"]
    for a, b in itertools.pairwise(rows):
        good = all(
            not s["constraints"] & (1 | 2 | 8 | 16)
            and s["headroom_mv"] >= limits["min_headroom_mv"]
            for s in (a, b)
        )
        if good and (b["tick"] - a["tick"]) % 2**32 <= run["gap_ticks"]:
            first, last = (
                ((s["tick"] - rows[0]["tick"]) % 2**32) / TICKS_MS for s in (a, b)
            )
            clean[int(first) : math.ceil(last) + 1] = True
    return clean


def starts(log, runs, limits):
    """Onsets by run. Most runs have none, which is not an error."""
    traces = log.traces([r["id"] for r in runs])
    found = {}
    for run in runs:
        if run["id"] not in traces:
            continue
        counts, current = decode(traces[run["id"]])
        if start := onset(counts, current, covered(run, len(counts), limits)):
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
