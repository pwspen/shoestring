"""Read-only inverse dynamics fit for the hanging two-link sweep."""

import zlib

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares
from scipy.signal import lfilter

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
    hz = settings.get("sample_hz", 1000)
    duration = settings["ms"]
    require(
        hz in (100, 200, 250, 500, 1000)
        and 2000 <= duration <= 40000
        and run["outcome"] == "Time limit"
        and len(run.get("trace", [])) * 1000 == duration * hz,
        "Need a complete sweep. Wait for trace download, then refresh.",
    )
    dt = 1 / hz
    require(
        not any(s["warnings"] & 64 or s["constraints"] & 10 for s in run["samples"]),
        "Voltage or thermal limiting. Discard this sweep.",
    )
    cfg, params = assembly(raw)
    if "sample_hz" in settings:
        words = np.asarray(run["trace"], dtype=np.int64)
        counts = ((words + 2048) & 4095) - 2048
        current = (words.astype(np.int32) >> 12) / 20000.0
        require(
            len(words) <= 4096
            and np.max(abs(counts)) <= 141 * (1000 // hz)
            and np.max(abs(current)) <= 7,
            "Invalid Learn links trace.",
        )
        x = np.cumsum(counts) * observer.RAD
        # Interval averages are centered half a sample before each position.
        current = (current + np.r_[current[1:], current[-1]]) / 2
    else:
        trace = observer.decode({"words": run["trace"]}, 0)
        x, current = trace.angle * observer.RAD, trace.current
    require(
        np.ptp(x)
        >= np.deg2rad(settings.get("min_span_deg", cfg["learning"]["min_span_deg"]))
        and x.min() < 0 < x.max(),
        "Insufficient motion in both directions to identify the links.",
    )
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
    hold = settings.get("holdout_ms", cfg["learning"]["holdout_ms"])
    require(500 <= hold <= duration - 1500, "Check learning holdout length.")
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
    fit = least_squares(
        lambda p: residual(p)[train],
        initial,
        bounds=([b * b / d, 0.0, 0.0, -0.1], [3 * a, 0.4, 0.05, 0.1]),
        x_scale="jac",
        max_nfev=60,
    )
    require(
        fit.success and not np.any(fit.active_mask[[0, 1, 3]]),
        "Fit hit a physical bound. Check geometry, friction and zero.",
    )
    # A block of adjacent filtered points is not independent. Refit the
    # linearized residual after deleting each successive 250 ms block.
    shifts = []
    for block in np.unique(train * 4 // hz):
        keep = train * 4 // hz != block
        delta, _, rank, _ = np.linalg.lstsq(fit.jac[keep], -fit.fun[keep], rcond=1e-6)
        require(rank == 4, "Cannot separate parameters from this motion.")
        shifts.append(delta)
    spread = np.max(np.abs(shifts), axis=0)

    def rms(p):
        return float(np.sqrt(np.mean(residual(p)[test] ** 2)) * 1000 / motor["nm_a"])

    before, after = rms(initial), rms(fit.x)

    def estimate(i, scale=1):
        value = fit.x[i]
        if fit.active_mask[i] or spread[i] >= abs(value):
            return "Unresolved"
        return f"{scale * value:.4g} ± {scale * spread[i]:.2g}"

    return {
        "Lower inertia · kg·m²": estimate(0),
        "Motor drag · N·m": estimate(1),
        "Hinge damping · mN·m·s/rad": estimate(2, 1000),
        "Held-out Iq RMS · mA": f"{before:.2f} → {after:.2f}",
        "Assessment": "No held-out improvement"
        if after >= before
        else "Improved on held-out motion",
    }
