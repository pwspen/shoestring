"""Fit every mechanical term together and predict runs the fit has not seen."""

import itertools
import math
import time
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import least_squares

from robot.dashboard import (
    breakaway,
    fit_data,
    fit_models,
    hardware,
    motor_fields,
    motor_fit,
)
from robot.xdrive import require

MAX_CASES = 32
FOLDS = 8  # unit: at most this many refits to predict every run
BUDGET = 120  # unit: seconds
BLOCK = 1  # unit: seconds of residuals treated as one observation
TORQUE = 0.1  # unit: disagreement with back EMF worth a warning
POINTS = 2500  # unit: plotted samples
ZERO = "down_deg"
# Terms the hardware can store, among its values or beside them. Link terms
# stay with the dimensions.
VALUES = ("transition_rad_s", "nm_a")
FITTED = tuple(key for fields in motor_fields.FITTED.values() for key in fields)


@dataclass
class Fit:
    """Terms shared by every run. Free zeros are kept per encoder session."""

    values: dict
    std: dict
    warnings: list = field(default_factory=list)
    error: float = 0.0


def options(schema, run=None):
    """Models and starting values for the load of a run, or the installed."""
    current = schema["hardware"]
    setup = hardware.snapshot(current)
    if run:
        setup = fit_data.basis(run["hardware"], current)
    return {
        "models": fit_models.available(setup["kind"]),
        "parameters": fit_models.parameters(setup),
        "links": hardware.LINKS,
        "fitted": FITTED,
        "modes": {mode.wire: mode.label for mode in motor_fields.MODES.values()},
        "dimensions": list(hardware.dimensions(setup)),
        "max_cases": MAX_CASES,
        "maximum": schema["history"]["max_runs"],
        "hardware": setup,
        # Estimates can only be saved to the load they came from.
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
        if key in hardware.LINKS and model == "rigid":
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
        if key not in ("bias_nm", ZERO):
            require(
                low >= 0
                and (
                    low > 0 or key not in ("upper_inertia", "nm_a", "transition_rad_s")
                ),
                f"Check physical range of {key}.",
            )
    return fixed, free, grid


def zero(frame):
    return f"{ZERO}@{frame}"


def at(p, m):
    """The terms of one run, with the zero of its own encoder session."""
    return p | {ZERO: p[zero(m.frame)] if zero(m.frame) in p else p.get(ZERO)}


def wrapped(degrees):
    return math.remainder(degrees, 360)


def seeds(motions, masks, frames):
    """A quadrature fit avoids a stationary point half a turn from the answer."""

    def joined(name):
        return np.concatenate(
            [getattr(m, name)[u] for m, u in zip(motions, masks, strict=True)]
        )

    x, v = joined("x"), joined("v")
    owner = np.concatenate(
        [np.full(np.sum(u), m.frame) for m, u in zip(motions, masks, strict=True)]
    )
    inside = [owner == frame for frame in frames]
    columns = [np.sin(x) * w for w in inside] + [np.cos(x) * w for w in inside]
    columns += [np.ones_like(x), v, joined("accel"), np.sign(v)]
    coef = np.linalg.lstsq(np.column_stack(columns), joined("current"), rcond=None)[0]
    n = len(frames)
    return np.degrees(np.arctan2(-coef[n : 2 * n], coef[:n])).tolist()


def uncertainty(fit, live, blocks):
    """Standard errors from whole blocks, since neighbouring samples agree."""
    jac = fit.jac[:, live]
    norm = np.linalg.norm(jac, axis=0)
    jac = jac / norm
    count = len(np.unique(blocks))
    if np.linalg.cond(jac) > 1e5:
        return None, (
            "Terms are indistinguishable. Fix correlated ones or add different motion."
        )
    if count <= jac.shape[1]:
        return None, "Too little motion to estimate uncertainty."
    scores = np.zeros((count, jac.shape[1]))
    np.add.at(scores, np.unique(blocks, return_inverse=True)[1], jac * fit.fun[:, None])
    inverse = np.linalg.inv(jac.T @ jac)
    spread = inverse @ (scores.T @ scores) @ inverse * count / (count - len(norm))
    return np.sqrt(np.diag(spread)) / norm, None


def optimize(model, motions, masks, fixed, free, deadline, warm=None):
    """Shared terms and one zero per session, by least squares on current."""
    masks = [np.asarray(u) for u in masks]
    frames = list(dict.fromkeys(m.frame for m in motions)) if ZERO in free else []
    shared = [key for key in free if key != ZERO]
    names = shared + [zero(frame) for frame in frames]

    def errors(vector):
        require(
            time.monotonic() < deadline,
            "Fit timed out. Reduce the sweep or run selection.",
        )
        p = fixed | dict(zip(names, vector.tolist(), strict=True))
        return np.concatenate(
            [
                (fit_models.prediction(model, m, at(p, m)) - m.current)[u]
                for m, u in zip(motions, masks, strict=True)
            ]
        )

    if not names:
        return Fit(dict(fixed), {}, [], rms(errors(np.array([]))))
    start, lo, hi = ([free[key][i] for key in shared] for i in range(3))
    if frames:
        first, low, high = free[ZERO]
        guess = seeds(motions, masks, frames)
        for angle in guess:
            if high - low >= 360:
                # Any angle is allowed, so center the search on the estimate.
                low, high = angle - 180, angle + 180
                first = angle
            elif free[ZERO][0] == 0 and low < angle < high:
                first = angle
            start.append(first)
            lo.append(low)
            hi.append(high)
            first, low, high = free[ZERO]
    if warm:
        start = [
            warm[k] if k in warm and a < warm[k] < b else s
            for k, s, a, b in zip(names, start, lo, hi, strict=True)
        ]
    # The solver keeps to the interior, so a term may start on its bound.
    fit = least_squares(errors, start, bounds=(lo, hi), x_scale="jac", max_nfev=60)
    p = fixed | dict(zip(names, fit.x.tolist(), strict=True))
    warnings = []
    if not fit.success:
        warnings.append("Solver did not converge.")
    std = dict.fromkeys(names)
    live = np.linalg.norm(fit.jac, axis=0) > 0
    # A term at zero, such as absent friction, is an answer. Another bound is not.
    stuck = [
        k
        for k, side, value in zip(names, fit.active_mask, fit.x, strict=True)
        if side and abs(value) > 1e-6
    ]
    if stuck:
        warnings.append(
            "Reached a bound: " + ", ".join(k.partition("@")[0] for k in stuck) + "."
        )
    live &= fit.active_mask == 0
    if live.any():
        blocks = np.concatenate(
            [
                (i << 32) + (np.flatnonzero(u) * m.dt // BLOCK).astype(np.int64)
                for i, (m, u) in enumerate(zip(motions, masks, strict=True))
            ]
        )
        spread, reason = uncertainty(fit, live, blocks)
        if reason:
            warnings.append(reason)
        else:
            std |= dict(zip(itertools.compress(names, live), spread.tolist()))
    return Fit(p, std, warnings, rms(fit.fun))


def rms(errors):
    return float(np.sqrt(np.mean(errors**2)) * 1000)


def located(model, motions, masks, fit, free, deadline):
    """Zeros for sessions the training never saw, from their own current."""
    p = dict(fit.values)
    missing = [m.frame for m in motions if ZERO in free and zero(m.frame) not in p]
    for frame in dict.fromkeys(missing):
        part = [(m, u) for m, u in zip(motions, masks, strict=True) if m.frame == frame]
        ms, us = zip(*part, strict=True)
        only = optimize(model, ms, us, p, {ZERO: free[ZERO]}, deadline)
        p[zero(frame)] = only.values[zero(frame)]
    return p, set(missing)


def folds(motions, tests):
    """Training and unseen parts as (motion, mask) lists.

    Chosen validation runs win. Otherwise every run is predicted by a fit to
    the others, or the last quarter of a single run by the rest of it.
    """
    whole = [(m, m.use) for m in motions]
    if tests:
        return [(whole, [(m, m.use) for m in tests])]
    if len(motions) > 1:
        count = min(FOLDS, len(motions))
        return [
            (
                [part for i, part in enumerate(whole) if i % count != k],
                [part for i, part in enumerate(whole) if i % count == k],
            )
            for k in range(count)
        ]
    (m,) = motions
    train, test = holdout(m)
    return [([(m, train)], [(m, test)])]


def holdout(m, minimum_seconds=0):
    """Reserve the last quarter, with a gap for smoothing on both sides."""
    index = np.flatnonzero(m.use)
    count = max(math.ceil(len(index) / 4), math.ceil(minimum_seconds / m.dt))
    require(count < len(index), "Recording too short to hold any back.")
    cut = index[-count]
    place = np.arange(len(m.x))
    train, test = m.use & (place < cut - m.gap), m.use & (place >= cut)
    require(train.any() and test.any(), "Recording too short to hold any back.")
    return train, test


def held_out(model, motions, tests, fixed, free, whole, baseline, deadline):
    """Score each run with terms from other motion, and with the saved ones."""
    checks, points = [], []
    split = folds(motions, tests)
    for train, unseen in split:
        fit = whole
        if not tests:
            fit = optimize(
                model, *zip(*train, strict=True), fixed, free, deadline, whole.values
            )
        ms, us = zip(*unseen, strict=True)
        p, new = located(model, ms, us, fit, free, deadline)
        old, _ = located(
            model, ms, us, Fit(baseline, {}), {ZERO: (0, -180, 180)}, deadline
        )
        for m, use in unseen:
            terms = at(p, m)
            error = (fit_models.prediction(model, m, terms) - m.current)[use]
            before = (fit_models.prediction(model, m, at(old, m)) - m.current)[use]
            spread = 1000 * float(np.std(m.current[use]))
            checks.append(
                {
                    "key": m.key,
                    "rms": rms(error),
                    "before": rms(before),
                    "spread": spread,
                    "count": int(np.sum(use)),
                    "own_zero": m.frame in new,
                    "used": float(np.mean(m.use)),
                    "notes": m.notes,
                }
            )
            drag = hardware.drag(terms).torques(m.v[use]) / terms["nm_a"] - error
            angle = np.rad2deg(m.x[use]) - terms[ZERO]
            points.append(
                np.column_stack((angle % 360, m.v[use], 1000 * error, 1000 * drag))
            )
    points = np.concatenate(points)
    points[:, 1] *= 30 / math.pi
    points = points[:: max(1, math.ceil(len(points) / POINTS))]
    order = {m.key: i for i, m in enumerate(tests or motions)}
    return sorted(checks, key=lambda c: order[c["key"]]), points


def explained(checks):
    """R² over all unseen motion. A short still run has little of its own."""
    error = sum(c["rms"] ** 2 * c["count"] for c in checks)
    total = sum(c["spread"] ** 2 * c["count"] for c in checks)
    return 1 - error / total if total else 0.0


def motion_warnings(motions, masks, fit, free, policy, model):
    """Can this motion distinguish the terms of the chosen model?"""
    p, notes = fit.values, []
    angles = np.sort(
        np.concatenate(
            [
                np.rad2deg(m.x[u]) - at(p, m)[ZERO]
                for m, u in zip(motions, masks, strict=True)
            ]
        )
        % 360
    )
    span = 360 - float(np.max(np.diff(angles, append=angles[0] + 360)))
    speed = np.concatenate([m.v[u] for m, u in zip(motions, masks, strict=True)])
    if model != "rigid" and p["inertia"] * p["upper_inertia"] <= p["coupling"] ** 2:
        notes.append("Inertia matrix is not positive definite.")
    if ZERO in free:
        if span < 90:
            notes.append(
                "Short arc. Gravity direction and bias may be indistinguishable."
            )
        if p["gravity_nm"] / p["nm_a"] * 1000 < policy["min_signal_ma"]:
            notes.append("Gravity signal too weak to locate down.")
        elif any(
            (fit.std[k] or 0) > policy["max_down_error_deg"]
            for k in fit.std
            if k.startswith(ZERO)
        ):
            notes.append("Gravity direction has high uncertainty.")
    if not (np.any(speed > 0) and np.any(speed < 0)):
        notes.append("One direction only. Drag and bias may be indistinguishable.")
    return span, notes


def review(model, motions, fit, free, policy, checks):
    span, notes = motion_warnings(
        motions, [m.use for m in motions], fit, free, policy, model
    )
    if explained(checks) < policy["min_r2"]:
        notes.append("Poor prediction of unseen motion. Review the load model.")
    if all(c["rms"] >= c["before"] for c in checks):
        notes.append("Predicts unseen motion no better than the saved hardware.")
    return span, notes


def evaluate(model, kind, motions, tests, terms, baseline, policy, deadline):
    fixed, free, grid = terms
    sessions = {m.frame for m in [*motions, *tests]}
    require(
        len(sessions) == 1
        or ZERO in free
        or (free.get("gravity_nm") or fixed.get("gravity_nm")) == 0,
        "Each encoder session has its own zero. Set Down to Fit.",
    )
    masks = [m.use for m in motions]
    cases, best = [], None
    for values in itertools.product(*grid.values()):
        choice = dict(zip(grid, values, strict=True))
        fit = optimize(model, motions, masks, fixed | choice, free, deadline)
        cases.append({"choice": choice, "train": fit.error})
        if best is None or fit.error < best[0].error:
            best = fit, fixed | choice
    fit, held = best
    checks, points = held_out(
        model, motions, tests, held, free, fit, baseline, deadline
    )
    span, notes = review(model, motions, fit, free, policy, checks)
    fastest = np.max(np.abs(points[:, 1]))
    speeds = np.linspace(-fastest, fastest, 201)
    curve = hardware.drag(fit.values).torques(speeds * math.pi / 30)
    zeros = [
        {
            "frame": frame,
            "down": wrapped(fit.values[zero(frame)]),
            "stderr": fit.std[zero(frame)],
            "resolved": fit.std[zero(frame)] is not None
            and fit.std[zero(frame)] <= policy["max_down_error_deg"],
        }
        for frame in dict.fromkeys(m.frame for m in motions)
        if zero(frame) in fit.values
    ]
    resolved = {k for k, s in fit.std.items() if s is not None} | set(grid)
    # A rigid load lumps the swinging link into its inertia.
    lumped = {"inertia"} if model == "rigid" and kind == hardware.PENDULUM else set()
    return {
        "model": model,
        "values": {k: v for k, v in fit.values.items() if "@" not in k},
        "stderr": {k: v for k, v in fit.std.items() if "@" not in k},
        "zeros": zeros,
        "warnings": fit.warnings + notes,
        "train": fit.error,
        "test": math.sqrt(np.mean([c["rms"] ** 2 for c in checks])),
        "before": math.sqrt(np.mean([c["before"] ** 2 for c in checks])),
        "runs": checks,
        "points": points.tolist(),
        "curve": np.column_stack((speeds, 1000 * curve / fit.values["nm_a"])).tolist(),
        "cases": cases,
        "span": span,
        "r2": explained(checks),
        "adopt": [k for k in VALUES + FITTED if k in resolved - lumped],
    }, fit


def analyze(log, schema, data):
    require(isinstance(data, dict), "Select training runs.")
    models = data.get("models")
    settings = data.get("parameters", {})
    runs, motions, tests, setup, skipped = fit_data.select(log, schema, data)
    require(
        data.get("version") == setup["version"],
        "Reload the parameters of this hardware before fitting.",
    )
    spec = fit_models.parameters(setup)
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
    baseline = {key: float(row[1]) for key, row in spec.items() if key != ZERO}
    limits = schema["identification"]
    starts = breakaway.starts(log, runs, limits["mechanical"])
    deadline = time.monotonic() + BUDGET
    results = []
    with np.errstate(over="raise", invalid="raise", divide="raise"):
        for model in models:
            result, fit = evaluate(
                model,
                setup["kind"],
                motions,
                tests,
                plans[model],
                baseline,
                limits["fit"],
                deadline,
            )
            result["breakaway"] = breakaway.report(
                starts, motions, lambda m, fit=fit: at(fit.values, m)
            )
            results.append(result)
    chosen = {m.key for m in motions}
    volts = motor_fit.back_emf([r for r in runs if r["id"] in chosen], schema)
    for result in results:
        used = result["values"]["nm_a"]
        if volts and volts["r2"] > 0.99 and abs(volts["nm_a"] / used - 1) > TORQUE:
            result["warnings"].append(
                f"Voltage suggests {volts['nm_a']:.2f} N·m/A, not {used:.2f}. "
                "Every torque here scales with it."
            )
    return {
        "results": results,
        "skipped": skipped,
        "back_emf": volts,
        "version": data["version"],
    }
