"""Run a headless fork study without generating manufacturing files."""

import argparse
import json
from pathlib import Path

from robot.arm import spec
from robot.arm.fea import report, study, verify
from robot.arm.fea.recording import Recorder


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--trials", type=int, default=15, help="number of candidate layouts to screen"
    )
    parser.add_argument("--out", type=Path, default=Path("build/fea"))
    parser.add_argument(
        "--verify-only",
        action="store_true",
        help="just check the shoulder reference problem",
    )
    args = parser.parse_args()
    if args.trials < 1:
        parser.error("--trials must be positive")
    check = verify.cantilever()
    if args.verify_only:
        print(json.dumps(check, indent=2))
        return
    arm = spec.load()
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    rec = Recorder(out / "fork.rrd")
    try:
        data, trials = study.run(arm, args.trials, rec)
    finally:
        rec.close()
    data["verification"] = check
    (out / "fork.json").write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
    (out / "fork.md").write_text("\n".join(report.lines(data)) + "\n")
    (out / "tradeoff.plot.json").write_text(json.dumps(report.tradeoff(data)) + "\n")
    report.export_trials(arm, out, trials)
    print(f"Selected {data['selected'] or 'none'}. See {out / 'fork.md'}.")


if __name__ == "__main__":
    main()
