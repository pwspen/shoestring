"""Validate a model on fresh motion before offering it to the next RUN."""

import math
import time

import numpy as np

from robot.dashboard import fit_data, fit_models, fitting, hardware
from robot.firmware_limits import OUTPUT_COUNTS
from robot.xdrive import require

# Adoption policy, independent of the drive's electrical and mechanical trips.
STEP = 0.10  # largest fractional change in acceleration per amp in one run
NOMINAL = 0.25  # gain and gravity must also agree with the measured dimensions
DRAG_STEP = 0.05  # A, or A per rad/s for viscous drag
IMPROVEMENT = 0.02  # ignore small changes in the held-out error


def candidate(setup, fit):
    """Keep unresolved terms. Bound what a single recording can change."""
    before = hardware.dynamics(setup)
    nominal = setup | {"fitted": {}}
    measured = hardware.dynamics(nominal)
    terms = {}
    for key in fitting.FITTED:
        uncertainty = fit.std.get(key)
        if uncertainty is None or not math.isfinite(uncertainty):
            continue
        value = fit.values[key]
        if key == "inertia":
            if uncertainty > STEP * hardware.load(before).resting_inertia:
                continue
            # Bound the effective gain, including the free link.
            gain = hardware.gain(
                setup | {"fitted": setup.get("fitted", {}) | {key: value}}
            )
            if (
                abs(gain / hardware.gain(setup) - 1) > STEP
                or abs(gain / hardware.gain(nominal) - 1) > NOMINAL
            ):
                continue
        elif key == "gravity_nm":
            if (
                abs(value - measured[key]) > NOMINAL * measured[key]
                or abs(value - before[key]) > STEP * before[key]
                or uncertainty > STEP * before[key]
            ):
                continue
        elif max(abs(value - before[key]), uncertainty) > DRAG_STEP * before["nm_a"]:
            continue
        terms[key] = value
    require(terms, "No well-resolved changes within bounds.")
    return terms


def evaluate(run, schema, records, recent=None):
    """Fit only the training prefix. Both models face exactly the same unseen tail."""
    require(run["outcome"] == "Idle", "Run did not finish with gates confirmed off.")
    require(not run["gaps"] and not run.get("lost"), "Recording has gaps.")
    setup = run["hardware"]
    require(
        setup["version"] == schema["hardware"]["version"],
        "Hardware changed since the run.",
    )
    m = fit_data.motion(run, schema, records)
    # A new encoder frame starts on reconnect or loss of continuity.
    # Within a frame the installed hardware and shaft reference are fixed.
    previous = [other for other in (recent or ()) if other.frame == m.frame]
    if recent is not None:
        recent.append(m)
    use, unseen = fitting.holdout(m, minimum_seconds=1)
    motions = [*previous, m]
    masks = [other.use for other in previous] + [use]
    model = "links" if setup["kind"] == hardware.PENDULUM else "rigid"
    fixed, free, _ = fitting.plan(fit_models.parameters(setup), model, {})
    deadline = time.monotonic() + fitting.BUDGET
    fit = fitting.optimize(model, motions, masks, fixed, free, deadline)
    if fit.warnings:
        raise ValueError(fit.warnings[0])
    policy = schema["identification"]["fit"]
    notes = fitting.motion_warnings(motions, masks, fit, free, policy, model)[1]
    if notes:
        raise ValueError(notes[0])

    old = hardware.dynamics(setup)
    zero = fitting.ZERO
    down = fitting.at(fit.values, m)[zero]
    if zero in free:
        require(
            fit.std[fitting.zero(m.frame)] is not None, "Unresolved gravity direction."
        )
        # If the old model has no angle reference, give it its own best zero
        # from training too. Neither gets to see validation current.
        marked = run["settings"].get("marked_down")
        if marked is not None:
            prior = marked * 360 / OUTPUT_COUNTS
            require(
                abs(fitting.wrapped(down - prior)) <= policy["max_down_error_deg"],
                "Fitted down disagrees with the marked angle.",
            )
        else:
            prior = fitting.optimize(
                model, motions, masks, old, {zero: free[zero]}, deadline
            )
            require(not prior.warnings, "Could not locate down for comparison.")
            prior = prior.values[fitting.zero(m.frame)]
    else:
        prior = down

    terms = candidate(setup, fit)

    def score(p, angle):
        predicted = fit_models.prediction(model, m, p | {zero: angle})
        return fitting.rms((predicted - m.current)[unseen])

    before = score(old, prior)
    after = score(old | terms, down)
    spread = 1000 * float(np.std(m.current[unseen]))
    result = {
        "before": before,
        "after": after,
        "training": [other.key for other in motions],
    }
    require(
        all(map(math.isfinite, (before, after, spread))), "Invalid validation data."
    )
    if not spread or 1 - (after / spread) ** 2 < policy["min_r2"]:
        return result | {"reason": "Poor prediction of unseen motion."}
    if after >= before * (1 - IMPROVEMENT):
        return result | {"reason": "No clear improvement on unseen motion."}
    if zero in free and run["settings"].get("encoder_frame"):
        result |= {
            "frame": m.frame,
            "down": round(fitting.wrapped(down) * OUTPUT_COUNTS / 360),
        }
    return result | {"terms": terms}


def learn(run, schema, records, recent=None):
    """A missing or unusable stream leaves the installed hardware alone."""
    require(records is not None and len(records), "Missing 1 kHz recording.")
    require(run["settings"].get("encoder_frame"), "Missing encoder reference.")
    with np.errstate(invalid="raise", over="raise", divide="raise"):
        result = evaluate(run, schema, records, recent)
    if "terms" in result:
        old = run["hardware"]
        result["from"] = {
            key: value
            for key, value in hardware.dynamics(old).items()
            if key in result["terms"]
        }
        result["previous_gain"] = old["gain"]
        result["hardware"] = hardware.learn(old, result["terms"])
    return result
