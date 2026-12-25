"""Read-only inverse dynamics fit for the hanging two-link sweep."""

from dataclasses import dataclass

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares
from scipy.signal import lfilter

from robot import firmware_limits
from robot.control import pendulum_rig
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


KEYS = ("inertia_kg_m2", "drag_nm", "hinge_damping_nm_s", "bias_nm")


@dataclass
class Fit:
    nominal: dict
    estimates: dict
    issues: list
    before: float
    after: float
    r2: float | None
    span: float
    holdout: int
    duration: int
    motion: list
    comparison: dict | None


def recorded(run, schema):
    """Links of a sweep. The first traces only name the original design."""
    setup, settings = run.get("hardware"), run["settings"]
    if setup:
        require(setup["kind"] == "pendulum", "Recorded without the pendulum.")
        return setup["values"]
    require(
        settings.get("balance_design") is not None
        and settings["balance_design"] == schema["hardware"].get("default_design"),
        "Model changed since recording.",
    )
    return schema["hardware"]["design"]


def decode(run, rig):
    settings = run["settings"]
    lim = firmware_limits.load()
    hz = settings.get("sample_rate", max(firmware_limits.learn_rates()))
    duration = settings["duration"]
    require(
        firmware_limits.learn_rate(hz)
        and duration > 0
        and run["outcome"] == "Time limit"
        and len(run.get("trace", [])) * 1000 == duration * hz,
        "Need a complete sweep. Wait for trace download, then refresh.",
    )
    limited = any(s["warnings"] & 64 or s["constraints"] & 10 for s in run["samples"])
    rad = 2 * np.pi / (rig["rotor_counts"] * rig["gear"])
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
        x = np.cumsum(counts) * rad
        # Interval averages are centered half a sample before each position.
        current = (current + np.r_[current[1:], current[-1]]) / 2
    else:
        trace = observer.decode({"words": run["trace"]}, 0)
        x, current = trace.angle * rad, trace.current
    return x, current, hz, limited


def fit_trace(run, rig, host, *, previous=None):
    x, current, hz, limited = decode(run, rig)
    settings = run["settings"]
    duration = settings["duration"]
    params = pendulum_rig.mechanics(rig)
    dt = 1 / hz
    span = np.rad2deg(np.ptp(x))
    require(span > 0, "No motion recorded.")
    wanted = settings.get("min_span", host["defaults"]["min_span"])
    a, b, d, g, h = params
    motor = rig

    # Smooth both sides of the torque equation before comparing them.
    # A local slope is far less noisy than raw count differences.
    def smooth(values):
        return gaussian_filter1d(values, 0.016 * hz)

    # A compact encoder trace for the workspace, in degrees.
    motion = np.rad2deg(x[:: max(1, len(x) // 400)]).round(4).tolist()
    x = smooth(x)
    v = np.gradient(x, dt)
    accel = np.gradient(v, dt)
    drag = smooth(np.tanh(v / motor["transition_rad_s"]))
    torque = smooth(current) * motor["nm_a"]
    hold = settings.get("holdout", host["defaults"]["holdout"])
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

    initial = np.array([a, rig["drag_nm"], rig["hinge_damping_nm_s"], rig["bias_nm"]])
    bounds = host["fit_max"]
    # A user-supplied reference may lie outside the search box.
    low = [b * b / d, 0, 0, -bounds["bias_nm"]]
    high = [
        bounds["inertia_ratio"] * a,
        bounds["drag_nm"],
        bounds["hinge_damping_nm_s"],
        bounds["bias_nm"],
    ]
    fit = least_squares(
        lambda p: residual(p)[train],
        np.clip(initial, low, high),
        bounds=(low, high),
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

    estimates = {}
    for i, key in enumerate(KEYS):
        if fit.active_mask[i] or spread[i] >= abs(fit.x[i]):
            estimates[key] = None
        else:
            estimates[key] = {"value": float(fit.x[i]), "sensitivity": float(spread[i])}

    held = torque[test]
    r2 = (
        float(1 - np.mean(residual(fit.x)[test] ** 2) / np.var(held))
        if np.var(held)
        else None
    )
    issues = []
    if limited:
        issues.append("Voltage or thermal limiting during the sweep")
    if run.get("gaps") or not run["samples"]:
        issues.append("Telemetry incomplete. Limiting cannot be ruled out.")
    if span < wanted or not x.min() < 0 < x.max():
        issues.append("Motion below fit span or one-sided")
    if not fit.success:
        issues.append("Fit did not converge")
    if after >= before:
        issues.append("No held-out improvement")
    if r2 is None or r2 <= 0:
        issues.append("No predictive gain over mean current")
    comparison = None
    nominal = dict(zip(KEYS, initial.tolist(), strict=True))
    if previous:
        # The entire sweep is unseen by the earlier estimates. Reconstruct
        # passive motion from rest using only this sweep's measured input.
        def whole(p):
            error = residual(p)[margin:-margin]
            return float(np.sqrt(np.mean(error**2)) * 1000 / rig["nm_a"])

        comparison = {
            "nominal_ma": whole(initial),
            "prior_ma": whole([previous.get(k, v) for k, v in nominal.items()]),
        }
    require(
        all(
            np.isfinite(value)
            for value in [before, after, span, *fit.x, *((comparison or {}).values())]
        )
        and (r2 is None or np.isfinite(r2)),
        "Unstable fit. Check the rig parameters and sampling rate.",
    )
    return Fit(
        nominal,
        estimates,
        issues,
        before,
        after,
        r2,
        float(span),
        hold,
        duration,
        motion,
        comparison,
    )


def identify(run):
    schema = motor_schema.load()
    fit = fit_trace(run, recorded(run, schema), schema["learn_defaults"])

    def estimate(i, scale=1):
        e = fit.estimates[KEYS[i]]
        return (
            f"{e['value'] * scale:.4g} ± {e['sensitivity'] * scale:.2g}"
            if e
            else "Unresolved"
        )

    return {
        "Lower inertia · kg·m²": estimate(0),
        "Motor drag · N·m": estimate(1),
        "Hinge damping · mN·m·s/rad": estimate(2, 1000),
        "Torque bias · N·m": estimate(3),
        "Held-out Iq RMS · mA": f"{fit.before:.2f} → {fit.after:.2f}",
        "Held-out R²": "—" if fit.r2 is None else f"{fit.r2:.3f}",
        "Motion span · °": f"{fit.span:.2f}"
        + (
            " · below fit span or one-sided"
            if any("span" in s for s in fit.issues)
            else ""
        ),
        "Limiting": next(
            (s for s in fit.issues if "limiting" in s or "Telemetry" in s), "None"
        ),
        "Assessment": "No held-out improvement"
        if fit.after >= fit.before
        else "Improved on held-out motion",
        "Quality": " · ".join(fit.issues) or "No warnings",
    }
