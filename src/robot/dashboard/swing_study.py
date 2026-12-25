"""Replay a saved design offline. No motor session, plan selection or deployment."""

import argparse
import json
from pathlib import Path

import numpy as np

from robot.control import balance_design, swing, swing_observer
from robot.dashboard import hardware, motor_schema
from robot.dashboard.swing_plans import Plans


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("design", type=int, help="Saved firmware design ID")
    parser.add_argument(
        "--batch",
        type=int,
        default=10001,
        help="Independent check stream (nonnegative)",
    )
    args = parser.parse_args()
    if args.batch < 0:
        parser.error("Use a nonnegative batch.")
    rig = motor_schema.load()["hardware"]
    if rig["kind"] != hardware.PENDULUM:
        parser.error("Select the matching pendulum configuration first.")
    plans = Plans(motor_schema.BALANCE_PATH.read_bytes(), rig)
    plan = plans.find(args.design)
    if plan is None:
        plan = plans.find(args.design, legacy=True)
    if plan is None or plan.knots is None:
        parser.error("No saved current knots for this design and configuration.")
    cfg, _ = balance_design.assembly(plans.raw, plans.values)
    if plan.balance_ms is not None:
        cfg = swing.timed(cfg, plan.catch_ms, plan.balance_ms)
    knots = np.asarray(plan.knots)
    scores, traces = swing_observer.compare(cfg, knots)
    plots = swing_observer.pretrip(traces)
    check, _ = swing_observer.compare(cfg, knots, batch=args.batch)
    report = {
        "design": args.design,
        "catch_ms": plan.catch_ms,
        "batch": args.batch,
        "search": scores,
        "independent": check,
        "matched": swing_observer.noise_study(cfg, knots),
    }
    out = Path("build")
    out.mkdir(exist_ok=True)
    for key, plot in plots.items():
        path = out / f"upper-{key}.plot.json"
        path.write_text(json.dumps(plot, allow_nan=False))
        print(path)
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
