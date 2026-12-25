"""Read-only calibration snapshot. No serial I/O, controller gains or session state."""

from dataclasses import asdict
from statistics import median

import numpy as np

from robot.control.pendulum_rig import mechanics
from robot.dashboard import motor_schema, pendulum_fit
from robot.xdrive import require


def pool(fits):
    """Equal weight per sweep. Never substitute a nominal for missing evidence."""
    estimates = {}
    for key in pendulum_fit.KEYS:
        resolved = {
            run_id: f.estimates[key]
            for run_id, f in fits.items()
            if not f.issues and f.estimates[key] is not None
        }
        if not resolved:
            continue
        values = [e["value"] for e in resolved.values()]
        # Block-deletion sensitivity isn't a statistical confidence interval.
        low = max(e["value"] - e["sensitivity"] for e in resolved.values())
        high = min(e["value"] + e["sensitivity"] for e in resolved.values())
        estimates[key] = {
            "value": median(values),
            "low": min(values),
            "high": max(values),
            "disagree": low > high,
            "sources": list(resolved),
        }
    return estimates


def guidance(rig, latest, result, prior):
    if not rig["matches"]:
        return "Reconcile the measured rig with the controller design before any powered test. Edited values are available for offline replay."
    if not latest:
        if "joint_g" not in rig["measured"]:
            return "Weigh the complete hinge with power disconnected. Verify both lever distances and ballast before interpreting a sweep."
        return "Verify travel, independent catches and hanging clearance. After commissioning, a complete hanging sweep supplies encoder and current data."
    if latest.issues:
        if any("limiting" in x.lower() for x in latest.issues):
            return "Check the recorded limits, temperature and telemetry gaps. This sweep is excluded from the estimate."
        if any("span" in x for x in latest.issues):
            return "Check hanging zero and free motion on both sides. A short or one-sided sweep cannot separate inertia from friction reliably."
        return "Check the torque constant, starting pose and encoder scale. This sweep did not give reliable held-out predictions."
    hinge = result.get("hinge_damping_nm_s")
    if not latest.estimates["hinge_damping_nm_s"] or (hinge and hinge["disagree"]):
        return "Measure passive hinge motion independently with video or an angle sensor. Damping is unresolved or varies beyond within-run sensitivity."
    if not prior or any(
        len(result.get(k, {}).get("sources", [])) < 2 for k in pendulum_fit.KEYS[:3]
    ):
        return "Compare another independent hanging recording on this rig. One sweep cannot show repeatability across releases."
    if latest.comparison["prior_ma"] >= latest.comparison["nominal_ma"] or any(
        e["disagree"] for e in result.values()
    ):
        return "Check repeatability of the zero, motor drag and torque per amp. Earlier estimates do not transfer consistently."
    if "nm_a" not in rig["measured"]:
        return "Verify output torque per amp independently. A scale error can shift inertia and friction together even when current prediction improves."
    return "Verify upper angle and breakaway friction independently. Current prediction from the lower encoder cannot establish upright stability."


def snapshot(log, replay=None):
    schema = motor_schema.load()
    rig = schema["hardware"]
    require(rig["kind"] == "pendulum", "Install the double pendulum first.")
    learn = schema["modes"]["learn"]
    host = learn["defaults_learn"]
    runs = [r for r in log.read()["runs"] if r["settings"]["mode"] == learn["wire"]]

    def same(r):
        try:
            return pendulum_fit.recorded(r, schema) == rig["values"]
        except ValueError:
            return False

    choices = [
        {
            "id": r["id"],
            "started": r["started"],
            "same": same(r),
            "outcome": r["outcome"],
        }
        for r in runs
    ]
    limit = schema["history"]["max_fit_runs"]
    recent = [r for r in choices if r["same"] and r["outcome"] == "Time limit"][:limit]
    fits = {}
    skipped = []

    def read(key):
        rows = log.read(key)["runs"]
        require(len(rows) == 1, "Run expired. Refresh the calibration.")
        return rows[0]

    prior = {}
    latest_id = None
    for row in reversed(recent):
        key = row["id"]
        earlier = pool(fits)
        try:
            fits[key] = pendulum_fit.fit_trace(
                read(key),
                rig["values"],
                host,
                previous={k: v["value"] for k, v in earlier.items()},
            )
            prior, latest_id = earlier, key
        except (ValueError, ArithmeticError, np.linalg.LinAlgError) as exc:
            skipped.append({"id": key, "reason": str(exc)})
    result = pool(fits)
    latest = fits.get(latest_id)
    a, b, d, g, h = mechanics(rig["values"])
    payload = {
        "version": rig["version"],
        "inputs": rig["values"],
        "measured": rig["measured"],
        "matches_design": rig["matches"],
        "learning_version": learn["version"],
        "runs": choices,
        "window": limit,
        "estimates": result,
        "prior": prior,
        "skipped": skipped,
        "latest": asdict(latest) if latest else None,
        "latest_id": latest_id,
        "next": guidance(rig, latest, result, prior),
        "model": {
            "inertia_kg_m2": float(a),
            "coupling_kg_m2": float(b),
            "upper_kg_m2": float(d),
            "lower_gravity_nm": float(g),
            "upper_gravity_nm": float(h),
        },
        "history": [
            {
                "id": key,
                "issues": f.issues,
                "before": f.before,
                "after": f.after,
                "estimates": f.estimates,
            }
            for key, f in reversed(fits.items())
        ],
    }
    if replay:
        require(any(r["id"] == replay for r in choices), "Select a hanging sweep.")
        run = read(replay)
        # A counterfactual fit never changes the recorded inputs or estimate.
        run = run | {
            "settings": run["settings"]
            | {k: learn["values"][k] for k in ("min_span", "holdout")}
        }
        payload["replay"] = asdict(pendulum_fit.fit_trace(run, rig["values"], host))
    return payload
