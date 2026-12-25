"""Compare bounded inverse-dynamics fits, keeping validation current out of selection."""

import itertools
import math
import time

import numpy as np
from scipy.optimize import least_squares

from robot.dashboard import fit_data, fit_models, hardware
from robot.xdrive import require

MAX_CASES = 32
ADOPT = ("drag_nm", "transition_rad_s", "nm_a")


def options(schema, run=None):
    """Models and starting values for a run's own hardware, or the installed."""
    current = schema["hardware"]
    setup = fit_data.setup(run, schema) if run else hardware.snapshot(current)
    return {
        "models": fit_models.available(setup["kind"]),
        "parameters": fit_models.parameters(setup["kind"], setup["values"]),
        "links": fit_models.LINKS,
        "adopt": ADOPT,
        "max_cases": MAX_CASES,
        "maximum": schema["history"]["max_fit_runs"],
        "hardware": setup,
        # Estimates can only be saved to the setup they came from.
        "installed": setup["version"] == current["version"],
    }


def number(value):
    require(
        type(value) in (int, float) and math.isfinite(value),
        "Enter finite parameter values.",
    )
    return float(value)


def plan(spec, model, settings):
    fixed, free, grid = {}, {}, {}
    for key, (_, initial, low, high, method) in spec.items():
        if key in fit_models.LINKS and model == "rigid":
            continue
        entry = settings.get(key, {})
        require(isinstance(entry, dict), "Check parameter controls.")
        method = entry.get("method", method)
        if method == "fixed":
            fixed[key] = number(entry.get("value", initial))
            low = fixed[key]
        else:
            low, high = number(entry.get("low", low)), number(entry.get("high", high))
            require(low < high, f"Check bounds for {key}.")
            if method == "fit":
                start = number(entry.get("value", initial))
                require(low <= start <= high, f"Start {key} inside bounds.")
                free[key] = (start, low, high)
            else:
                count = entry.get("steps")
                require(
                    method == "sweep"
                    and type(count) is int
                    and 2 <= count <= MAX_CASES,
                    f"Use 2–{MAX_CASES} steps for {key}.",
                )
                grid[key] = np.linspace(low, high, count).tolist()
        if key not in ("bias_nm", "down_deg"):
            require(
                low >= 0
                and (
                    low > 0 or key not in ("upper_inertia", "nm_a", "transition_rad_s")
                ),
                f"Check physical range of {key}.",
            )
    return fixed, free, grid


def joined(motions, field, mask):
    return np.concatenate([getattr(m, field)[getattr(m, mask)] for m in motions])


def optimize(model, motions, fixed, free, deadline):
    def errors(vector):
        require(
            time.monotonic() < deadline,
            "Fit timed out. Reduce the sweep or run selection.",
        )
        p = fixed | dict(zip(free, vector.tolist(), strict=True))
        return np.concatenate(
            [
                (fit_models.prediction(model, m, p) - m.current)[m.train]
                for m in motions
                if m.train.any()
            ]
        )

    if not free:
        return fixed, {}, [], errors(np.array([]))
    start, lo, hi = map(np.array, zip(*free.values(), strict=True))
    if "down_deg" in free and model != "linear":
        # A quadrature fit avoids a stationary point half a turn from the answer.
        x, v, a, i = (
            joined(motions, k, "train") for k in ("x", "v", "accel", "current")
        )
        mat = np.column_stack((np.sin(x), np.cos(x), np.ones_like(x), v, a, np.sign(v)))
        sine, cosine = np.linalg.lstsq(mat, i, rcond=None)[0][:2]
        j = list(free).index("down_deg")
        seed = math.degrees(math.atan2(-cosine, sine))
        if start[j] == 0 and lo[j] < seed < hi[j]:
            start[j] = seed
    fit = least_squares(errors, start, bounds=(lo, hi), x_scale="jac", max_nfev=60)
    warnings = []
    if not fit.success:
        warnings.append("Solver did not converge.")
    if np.any(fit.active_mask):
        warnings.append("A fitted value reached a bound.")
    norm = np.linalg.norm(fit.jac, axis=0)
    scaled = fit.jac / np.maximum(norm, np.finfo(float).eps)
    cond = np.linalg.cond(scaled)
    std = dict.fromkeys(free)
    if cond > 1e5 or np.any(norm == 0) or len(fit.fun) <= len(free):
        warnings.append(
            "Parameters are indistinguishable. Fix correlated terms or add different motion."
        )
    else:
        variance = fit.fun @ fit.fun / (len(fit.fun) - len(free))
        stderr = np.sqrt(np.diag(np.linalg.pinv(scaled.T @ scaled)) * variance) / norm
        std = dict(zip(free, stderr.tolist(), strict=True))
    p = fixed | dict(zip(free, fit.x.tolist(), strict=True))
    return p, std, warnings, fit.fun


def rms(errors):
    return float(np.sqrt(np.mean(errors**2)) * 1000)


def evaluate(model, motions, fixed, free, grid, policy, deadline):
    cases = []
    best = None
    for values in itertools.product(*grid.values()):
        choice = dict(zip(grid, values, strict=True))
        p, std, warnings, errors = optimize(
            model, motions, fixed | choice, free, deadline
        )
        score = rms(errors)
        cases.append({"choice": choice, "train": score})
        if best is None or score < best[0]:
            best = score, p, std, warnings
    train, p, std, warnings = best
    x = joined(motions, "x", "train")
    angles = np.sort(np.rad2deg(x) % 360)
    span = 360 - float(np.max(np.diff(angles, append=angles[0] + 360)))
    if model != "rigid" and p["inertia"] * p["upper_inertia"] <= p["coupling"] ** 2:
        warnings.append("Inertia matrix is not positive definite.")
    if model == "linear" and "down_deg" not in fixed and "bias_nm" not in fixed:
        warnings.append(
            "Linear gravity cannot distinguish down from constant bias. Fix one."
        )
    if model == "linear" and any(
        np.max(abs(np.angle(np.exp(1j * (m.x - math.radians(p["down_deg"])))))) > 0.35
        for m in motions
    ):
        warnings.append("Outside the small-angle approximation. Try nonlinear links.")
    if span < 90 and "down_deg" not in fixed:
        warnings.append(
            "Short arc. Gravity direction and bias may be indistinguishable."
        )
    if (std.get("down_deg") or 0) > policy["max_turn_deviation_deg"]:
        warnings.append("Gravity direction has high uncertainty.")
    if p["gravity_nm"] / p["nm_a"] * 1000 < policy["min_signal_ma"]:
        warnings.append("Gravity signal too weak to locate down.")
    if not (
        np.any(joined(motions, "v", "train") > 0)
        and np.any(joined(motions, "v", "train") < 0)
    ):
        warnings.append("One direction only. Drag and bias may be indistinguishable.")
    checks = []
    points = []
    for m in motions:
        if not m.test.any():
            continue
        e = (fit_models.prediction(model, m, p) - m.current)[m.test]
        variance = float(np.var(m.current[m.test]))
        r2 = 1 - float(np.mean(e**2)) / variance if variance > 0 else None
        checks.append({"key": m.key, "rms": rms(e), "r2": r2})
        sample = slice(None, None, max(1, math.ceil(len(e) / 300)))
        points.extend(
            np.column_stack(
                (np.rad2deg(m.x[m.test]) % 360, m.v[m.test] * 30 / math.pi, e * 1000)
            )[sample].tolist()
        )
    if any(c["r2"] is None or c["r2"] < policy["min_r2"] for c in checks):
        warnings.append(
            "Poor held-out prediction. Review the load model and excitation."
        )
    test = math.sqrt(sum(c["rms"] ** 2 for c in checks) / len(checks))
    return {
        "model": model,
        "values": p,
        "stderr": std,
        "warnings": warnings,
        "train": train,
        "test": test,
        "runs": checks,
        "points": points,
        "cases": cases,
        "span": span,
        "adopt": [k for k in ADOPT if k in free or k in grid] if not warnings else [],
    }


def analyze(log, schema, data):
    require(isinstance(data, dict), "Select training runs.")
    models = data.get("models")
    settings = data.get("parameters", {})
    motions, setup = fit_data.select(log, schema, data)
    require(
        data.get("version") == setup["version"],
        "Reload the parameters of this hardware before fitting.",
    )
    spec = fit_models.parameters(setup["kind"], setup["values"])
    require(
        isinstance(models, list)
        and models
        and all(
            isinstance(m, str) and m in fit_models.available(setup["kind"])
            for m in models
        )
        and len(set(models)) == len(models)
        and isinstance(settings, dict)
        and settings.keys() <= spec.keys(),
        "Select valid models and parameters.",
    )
    plans = {model: plan(spec, model, settings) for model in models}
    require(
        sum(math.prod(map(len, grid.values())) for _, _, grid in plans.values())
        <= MAX_CASES,
        f"Reduce sweeps to {MAX_CASES} combinations including models.",
    )
    deadline = time.monotonic() + 60
    with np.errstate(over="raise", invalid="raise", divide="raise"):
        results = [
            evaluate(model, motions, *plans[model], schema["gravity"]["fit"], deadline)
            for model in models
        ]
    return {"results": results, "frame": motions[0].frame, "version": data["version"]}
