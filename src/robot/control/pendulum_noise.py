"""Estimate quiet count spread and current tracking residuals from stored runs."""

import json
import sqlite3
from contextlib import closing

import numpy as np


def measure(path, cfg):
    quiet, moving, periods = [], [], []
    count = runs = 0
    n = cfg["window"]
    with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)) as db:
        db.execute("BEGIN")
        for (key,) in db.execute("SELECT id FROM runs ORDER BY id"):
            runs += 1
            window = []
            for (raw,) in db.execute(
                "SELECT report FROM samples WHERE id=? ORDER BY seq", (key,)
            ):
                row = json.loads(raw)
                count += 1
                if row["state"] != "drive" or row["fault"] != "OK":
                    window.clear()
                    continue
                if window:
                    gap = (row["tick"] - window[-1]["tick"]) % 2**32 / cfg["ticks_ms"]
                    if not 0 < gap <= cfg["max_gap_ms"]:
                        window.clear()
                    else:
                        periods.append(gap)
                window.append(row)
                if len(window) == n:
                    rotor = np.array([r["rotor"] for r in window], float)
                    residual = np.array([r["q"] - r["target"] for r in window])
                    if np.ptp(rotor) <= cfg["quiet_span_counts"]:
                        quiet.append((rotor.std(ddof=1), residual.std(ddof=1)))
                    else:
                        moving.append(residual.std(ddof=1))
                    window.clear()
    if not quiet or not moving:
        raise ValueError("Need quiet and moving drive windows to estimate noise")
    return {
        "runs": runs,
        "reports": count,
        "period_ms": float(np.median(periods)),
        "quiet": len(quiet),
        "moving": len(moving),
        "rotor_counts": round(float(np.median(quiet, axis=0)[0]), 3),
        "quiet_ma": round(float(np.median(quiet, axis=0)[1]), 2),
        "moving_ma": round(float(np.median(moving)), 2),
    }
