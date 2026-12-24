"""Read-only inverse dynamics fit for the hanging two-link sweep."""

import zlib

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares
from scipy.signal import lfilter

from robot import firmware_limits
from robot.control.balance_design import assembly
from robot.dashboard import motor_schema, observer
from robot.xdrive import require


def hinge(x, coupling, frequency_sq, decay, dt):
    """Passive small-angle hinge response from rest. Both angles from down."""
    # z=y+coupling*x eliminates x''. Integrate velocity then angle, as
    # in the firmware. The damping term opposes relative velocity.
    drive = frequency_sq * coupling * x + decay * (1 + coupling) * np.gradient(x, dt)
    z = lfilter(
        [0, dt**2], [1, decay * dt + frequency_sq * dt**2 - 2, 1 - decay * dt], drive
    )
    return z - coupling * x


def identify(run):
    raw = motor_schema.BALANCE_PATH.read_bytes()
    require(
        run["settings"]["balance_design"] == zlib.crc32(raw),
        "Model changed since recording.",
    )
    settings = run["settings"]
    lim = firmware_limits.load()
    host = motor_schema.load()["learning"]
    hz = settings.get("sample_rate", max(firmware_limits.learn_rates()))
    duration = settings["duration"]
    require(
        firmware_limits.learn_rate(hz)
        and duration > 0
        and run["outcome"] == "Time limit"
        and len(run.get("trace", [])) * 1000 == duration * hz,
        "Need a complete sweep. Wait for trace download, then refresh.",
    )
    dt = 1 / hz
    limited = any(s["warnings"] & 64 or s["constraints"] & 10 for s in run["samples"])
    cfg, params = assembly(raw)
    if "sample_rate" in settings:
        words = np.asarray(run["trace"], dtype=np.int64)
        counts = ((words + 2048) & 4095) - 2048
        current = (words.astype(np.int32) >> 12) / 20000.0
        fastest = firmware_limits.window_counts() - 1
        require(
            len(words) <= lim["trace"]["samples"]
            and np.max(abs(counts)) <= fastest * (1000 // hz)
            and np.max(abs(current)) <= lim["protection"]["max_current_ma"] / 1000,
            "Invalid Learn links trace.",
        )
        x = np.cumsum(counts) * observer.RAD
        # Interval averages are centered half a sample before each position.
        current = (current + np.r_[current[1:], current[-1]]) / 2
    else:
        trace = observer.decode({"words": run["trace"]}, 0)
        x, current = trace.angle * observer.RAD, trace.current
    span = np.rad2deg(np.ptp(x))
    require(span > 0, "No motion recorded.")
    wanted = settings.get("min_span", cfg["learning"]["min_span_deg"])
    a, b, d, g, h = params
    motor = cfg["motor"]

    # Smooth both sides of the torque equation before comparing them.
    # A local slope is far less noisy than raw count differences.
    def smooth(values):
        return gaussian_filter1d(values, 0.016 * hz)

    x = smooth(x)
    v = np.gradient(x, dt)
    accel = np.gradient(v, dt)
    drag = smooth(np.tanh(v / motor["transition_rad_s"]))
    torque = smooth(current) * motor["nm_a"]
    hold = settings.get("holdout", cfg["learning"]["holdout_ms"])
    require(
        host["min_holdout_ms"] <= hold <= duration - host["min_fit_ms"],
        "Check the holdout against motor.toml learning.min_holdout_ms and min_fit_ms.",
    )
    split = (duration - hold) * hz // 1000
    margin = round(0.08 * hz)
    stride = max(1, round(0.01 * hz))
    train = np.arange(margin, split - margin, stride)
    test = np.arange(split + margin, len(x) - margin, stride)

    def residual(p):
        inertia, friction, damping, bias = p
        y = hinge(x, b / d, h / d, damping / d, dt)
        w = np.gradient(y, dt)
        return (
            inertia * accel
            + b * np.gradient(w, dt)
            + g * x
            + friction * drag
            + damping * (v - w)
            + bias
            - torque
        )

    initial = np.array([a, motor["drag_nm"], 0.0, 0.0])
    bounds = host["fit_max"]
    fit = least_squares(
        lambda p: residual(p)[train],
        initial,
        bounds=(
            [b * b / d, 0.0, 0.0, -bounds["bias_nm"]],
            [
                bounds["inertia_ratio"] * a,
                bounds["drag_nm"],
                bounds["hinge_damping_nm_s"],
                bounds["bias_nm"],
            ],
        ),
        x_scale="jac",
        max_nfev=60,
    )
    # Estimates at a bound read Unresolved below. The fit is still shown.
    # A block of adjacent filtered points is not independent. Refit the
    # linearized residual after deleting each successive 250 ms block.
    shifts = []
    for block in np.unique(train * 4 // hz):
        keep = train * 4 // hz != block
        delta, _, rank, _ = np.linalg.lstsq(fit.jac[keep], -fit.fun[keep], rcond=1e-6)
        # A block whose removal leaves a parameter undetermined has unbounded
        # sensitivity, which reads Unresolved.
        shifts.append(delta if rank == len(initial) else np.full(len(initial), np.inf))
    spread = np.max(np.abs(shifts), axis=0) if shifts else np.full(len(initial), np.inf)

    def rms(p):
        return float(np.sqrt(np.mean(residual(p)[test] ** 2)) * 1000 / motor["nm_a"])

    before, after = rms(initial), rms(fit.x)

    def estimate(i, scale=1):
        value = fit.x[i]
        if fit.active_mask[i] or spread[i] >= abs(value):
            return "Unresolved"
        return f"{scale * value:.4g} ± {scale * spread[i]:.2g}"

    held = torque[test]
    r2 = (
        1 - np.mean(residual(fit.x)[test] ** 2) / np.var(held) if np.var(held) else None
    )
    return {
        "Lower inertia · kg·m²": estimate(0),
        "Motor drag · N·m": estimate(1),
        "Hinge damping · mN·m·s/rad": estimate(2, 1000),
        "Held-out Iq RMS · mA": f"{before:.2f} → {after:.2f}",
        "Held-out R²": "—" if r2 is None else f"{r2:.3f}",
        "Motion span · °": f"{span:.2f}"
        + (
            ""
            if span >= wanted and x.min() < 0 < x.max()
            else " · below fit span or one-sided"
        ),
        "Limiting": "Voltage or thermal limiting during the sweep"
        if limited
        else "None",
        "Assessment": "No held-out improvement"
        if after >= before
        else "Improved on held-out motion",
    }
