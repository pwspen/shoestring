"""Read-only inverse dynamics fit for the hanging two-link sweep."""

import zlib

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares
from scipy.signal import lfilter

from robot.control.balance_design import assembly
from robot.dashboard import motor_schema, observer
from robot.xdrive import require

DT = 0.001


def hinge(x, coupling, frequency_sq, decay):
    """Passive small-angle hinge response from rest. Both angles from down."""
    # z=y+coupling*x eliminates x''. Integrate velocity then angle, as
    # in the firmware. The damping term opposes relative velocity.
    drive = frequency_sq * coupling * x + decay * (1 + coupling) * np.gradient(x, DT)
    z = lfilter(
        [0, DT**2], [1, decay * DT + frequency_sq * DT**2 - 2, 1 - decay * DT], drive
    )
    return z - coupling * x


def identify(run):
    raw = motor_schema.BALANCE_PATH.read_bytes()
    require(
        run["settings"]["balance_design"] == zlib.crc32(raw),
        "Model changed since recording.",
    )
    require(
        run["outcome"] == "Time limit" and len(run.get("trace", [])) == 4000,
        "Need a complete four-second sweep. Wait for the trace download, then refresh.",
    )
    require(
        not any(s["warnings"] & 64 or s["constraints"] & 10 for s in run["samples"]),
        "Voltage or thermal limiting. Discard this sweep.",
    )
    cfg, params = assembly(raw)
    trace = observer.decode({"words": run["trace"]}, 0)
    x = trace.angle * observer.RAD
    require(
        np.ptp(x) >= np.deg2rad(cfg["learning"]["min_span_deg"])
        and x.min() < 0 < x.max(),
        "Insufficient motion in both directions to identify the links.",
    )
    a, b, d, g, h = params
    motor = cfg["motor"]

    # Smooth both sides of the torque equation before comparing them.
    # A local slope is far less noisy than raw count differences.
    def smooth(values):
        return gaussian_filter1d(values, 16)

    x = smooth(x)
    v = np.gradient(x, DT)
    accel = np.gradient(v, DT)
    drag = smooth(np.tanh(v / motor["transition_rad_s"]))
    torque = smooth(trace.current) * motor["nm_a"]
    hold = cfg["learning"]["holdout_ms"]
    require(500 <= hold <= 1500, "Check learning holdout length.")
    train = np.arange(80, len(x) - hold - 80, 10)
    test = np.arange(len(x) - hold + 80, len(x) - 80, 10)

    def residual(p):
        inertia, friction, damping, bias = p
        y = hinge(x, b / d, h / d, damping / d)
        w = np.gradient(y, DT)
        return (
            inertia * accel
            + b * np.gradient(w, DT)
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
    for block in np.unique(train // 250):
        keep = train // 250 != block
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
