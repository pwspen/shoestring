"""Compare motor-only replays without opening a motor session."""

import threading
from dataclasses import replace
from itertools import pairwise

import numpy as np

from robot.control import balance_design, swing, swing_trials
from robot.dashboard import hardware, motor_schema
from robot.dashboard.swing_plans import Plan, Plans
from robot.xdrive import require


def rank(results, plan):
    score = results["Search"]
    return score["wins"], -score["lost"], -plan.catch_ms


def attempt(plans, plan, results):
    return {
        "seed": plan.seed,
        "catch": plan.catch_ms,
        "design": plans.design(plan),
        "results": results,
    }


def durations(batch):
    """Cover short, reference and longer swings, varying the grid on retries."""
    if batch == 0:
        return [1800, swing.SWING_MS, 3400, swing.MAX_SWING_MS]
    rng = np.random.default_rng(batch)
    bounds = np.linspace(10, swing.MAX_SWING_MS // swing.INTERVAL + 1, 5, dtype=int)
    return [int(rng.integers(lo, hi)) * swing.INTERVAL for lo, hi in pairwise(bounds)]


class Planner:
    def __init__(self):
        self.lock = threading.Lock()
        self.latest = {}

    def run(self, data):
        require(
            data in ({"optimize": True}, {"optimize": False}),
            "Choose replay or optimization.",
        )
        search = data["optimize"]
        if search:
            require(self.lock.acquire(blocking=False), "A search is already running.")
        try:
            return self._run(search)
        except (ArithmeticError, np.linalg.LinAlgError) as exc:
            raise ValueError("Check the model parameters and drive limits.") from exc
        finally:
            if search:
                self.latest = {}
                self.lock.release()

    def _run(self, search):
        raw = motor_schema.BALANCE_PATH.read_bytes()
        rig = motor_schema.load()["hardware"]
        require(
            rig["kind"] == hardware.PENDULUM,
            "Install a double pendulum in Motor control to plan for it.",
        )
        plans = Plans(raw, rig)
        cfg, _ = balance_design.assembly(raw, plans.values)
        info = {
            "name": rig["name"],
            "lower": rig["values"]["lower_mm"],
            "upper": rig["values"]["upper_mm"],
            "stride": swing.STRIDE,
            "ceiling": swing.MAX_SWING_MS,
            "window": swing.BALANCE_MS,
            "speed": swing.speed_limit(cfg),
            "requestedSpeed": cfg["motor"]["speed_limit_rpm"],
            "trials": swing_trials.SEARCH,
            "checkTrials": swing_trials.CHECK,
            "assumptions": swing_trials.assumptions(),
            "version": rig["version"],
        }
        baseline = (
            replace(plans.best, balance_ms=swing.BALANCE_MS) if search else plans.best
        )
        winner = baseline
        _, results, frames = plans.evaluate(winner)
        attempts = []
        if search:
            attempts.append(attempt(plans, baseline, results) | {"baseline": True})
            # A previous winner can outperform the latest one with adaptive gains.
            if plans.rescore:
                for saved in dict.fromkeys(plans.winners[:-1]):
                    candidate = replace(saved, balance_ms=swing.BALANCE_MS)
                    if candidate == baseline:
                        continue
                    _, cases, trace = plans.evaluate(candidate)
                    attempts.append(attempt(plans, candidate, cases))
                    if rank(cases, candidate) > rank(results, winner):
                        winner, results, frames = candidate, cases, trace
            seeds = plans.seeds()
            times = durations((plans.next_seed - 1) // len(seeds))
            for index, (seed, catch) in enumerate(zip(seeds, times, strict=True), 1):
                trial = swing.timed(cfg, catch)
                stage = info | {
                    "candidate": index,
                    "catch": catch,
                    "total": len(seeds),
                    "seed": seed,
                    "attempts": attempts.copy(),
                    "best": results["Search"],
                }
                self.latest = stage
                knots = swing.search(
                    trial,
                    lambda i, k, stage=stage: self.progress(cfg, stage, i, k),
                    seed=seed,
                )
                candidate = Plan(seed, tuple(knots.tolist()), swing.BALANCE_MS)
                self.latest = stage | {"scoring": True}
                _, cases, trace = plans.evaluate(candidate)
                attempts.append(attempt(plans, candidate, cases))
                if rank(cases, candidate) > rank(results, winner):
                    winner, results, frames = candidate, cases, trace

            # Freeze the selection before drawing the independent validation set.
            self.latest = info | {"checking": True, "attempts": attempts}
        _, results, frames = plans.evaluate(
            winner, check_batch=plans.check_batch(search)
        )
        current = motor_schema.load()["hardware"]
        require(
            current["version"] == rig["version"]
            and Plans(motor_schema.BALANCE_PATH.read_bytes(), current).path
            == plans.path,
            "Hardware or model changed. Reload the planner.",
        )
        changed = winner != plans.best
        if search:
            plans.save(winner)
        board = None
        if current["matches"]:
            installed = plans.find(current["controller"])
            if installed is not None:
                board = {
                    "verified": current["verified"] == current["controller"],
                    "design": current["controller"],
                    "seed": installed.seed,
                    "catch": installed.catch_ms,
                    "duration": installed.duration(cfg),
                    "results": results
                    if installed == winner
                    else plans.evaluate(installed)[1],
                }
        return info | {
            "design": plans.design(winner),
            "seed": winner.seed,
            "catch": winner.catch_ms,
            "duration": winner.duration(cfg),
            "board": board,
            "results": results,
            "frames": frames,
            "attempts": attempts,
            "improved": winner != baseline,
            "changed": changed,
        }

    def progress(self, cfg, stage, i, knots):
        # Display the same integration step used in the search. A single
        # coarse step per plot sample can diverge for long swings.
        with np.errstate(over="ignore", invalid="ignore"):
            trace = swing.rollout(cfg, knots[None], 10)[:: swing.STRIDE // 10, :, 0]
        if not np.isfinite(trace).all():
            return
        amps = np.interp(
            np.arange(len(trace)) * swing.STRIDE,
            np.arange(len(knots)) * swing.INTERVAL,
            knots,
        )
        self.latest = stage | {
            "iteration": i,
            "frames": np.column_stack([trace, amps]).tolist(),
        }
