"""Torque per amp from the drive's own voltage. No control or settings writes."""

import numpy as np

from robot.dashboard.motor_policy import TICKS_S
from robot.xdrive import require

TERMS = 4  # unit: regression columns including the constant


def regression(columns, y):
    """Least squares with its R² and condition number. Never refuses a fit."""
    x = np.column_stack(columns + [np.ones_like(y)])
    scale = np.linalg.norm(x, axis=0)
    require(np.all(scale > 0) and np.var(y) > 0, "A fitted quantity never varied.")
    fit = np.linalg.lstsq(x / scale, y, rcond=None)[0] / scale
    residual = y - x @ fit
    spread = np.var(y)
    r2 = 1 - np.var(residual) / spread if spread > 0 else float("nan")
    return fit, float(np.std(residual)), float(r2), float(np.linalg.cond(x / scale))


def back_emf(runs, schema):
    """Torque per amp from voltage against speed. Cross-checks the hardware."""
    limits = schema["identification"]["mechanical"]
    blocks = []
    for run in runs:
        rows = [
            (s["tick"], s["speed"], s["q"], s["vq_mv"], s["d"], s["headroom_mv"])
            for s in run["samples"]
            if s["state"] == "drive" and s.get("vq_mv") is not None
        ]
        # Keep the window duration fixed when combining different report rates.
        hz = run.get("poll_hz", schema["telemetry"]["poll_hz"])
        gap = run.get("gap_ticks", schema["telemetry"]["gap_ticks"]) / TICKS_S
        span = max(1, round(hz * limits["window_ms"] / 1000))
        for start in range(0, len(rows) - span, span):
            tick, rpm, q, v, d, margin = np.asarray(
                rows[start : start + span + 1], dtype=float
            ).T
            dt = np.diff(tick) % 2**32 / TICKS_S
            speed = rpm * (np.pi / 30000)
            if (
                max(dt) > gap
                or min(abs(speed)) < limits["min_speed_rad_s"]
                or min(speed) * max(speed) < 0
                # Unlike torque, q voltage includes a term in d current.
                or max(abs(d)) > limits["max_d_ma"]
                or min(margin) < limits["min_headroom_mv"]
            ):
                continue

            def mean(y, dt=dt):
                return ((y[1:] + y[:-1]) / 2) @ dt / sum(dt)

            blocks.append(
                (mean(speed), mean(q) / 1000, mean(v) / 1000, mean(np.sign(q)))
            )
    if len(blocks) <= TERMS:
        return None
    w, i, v, sign = np.array(blocks).T
    try:
        (ke, r, _, _), _, r2, condition = regression([w, i, sign], v)
    except ValueError:
        return None
    # Amplitude-invariant dq with gearbox output speed. Gear losses are extra.
    return {
        "nm_a": 1.5 * ke,
        "resistance": r,
        "r2": r2,
        "condition": condition,
        "windows": len(blocks),
    }
