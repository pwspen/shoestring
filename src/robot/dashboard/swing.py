"""Compare motor-only replays without opening a motor session."""

import threading

import numpy as np

from robot.control import balance_design, swing
from robot.dashboard import hardware, motor_schema
from robot.dashboard.swing_plans import Plan, Plans
from robot.xdrive import require


def rank(results):
    matched = results["Matched"]
    return -matched["lost"], matched["wins"]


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
            "catch": swing.SWING_MS,
            "speed": swing.speed_limit(cfg),
            "requestedSpeed": cfg["motor"]["speed_limit_rpm"],
            "trials": cfg["simulation"]["trials"],
            "version": rig["version"],
        }
        winner = plans.best
        _, results, frames = plans.evaluate(winner)
        attempts = []
        if search:
            seeds = plans.seeds()
            for index, seed in enumerate(seeds, 1):
                stage = info | {
                    "candidate": index,
                    "total": len(seeds),
                    "seed": seed,
                    "attempts": attempts.copy(),
                    "best": results["Matched"],
                }
                self.latest = stage
                knots = swing.search(
                    cfg,
                    lambda i, k, stage=stage: self.progress(cfg, stage, i, k),
                    seed=seed,
                )
                candidate = Plan(seed, tuple(knots.tolist()))
                self.latest = stage | {"scoring": True}
                _, cases, trace = plans.evaluate(candidate)
                attempts.append(
                    {
                        "seed": seed,
                        "design": plans.design(candidate),
                        **cases["Matched"],
                    }
                )
                if rank(cases) > rank(results):
                    winner, results, frames = candidate, cases, trace

        current = motor_schema.load()["hardware"]
        require(
            current["version"] == rig["version"]
            and Plans(motor_schema.BALANCE_PATH.read_bytes(), current).path
            == plans.path,
            "Hardware or model changed. Reload the planner.",
        )
        improved = winner != plans.best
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
                    "results": plans.evaluate(installed)[1],
                }
        return info | {
            "design": plans.design(winner),
            "seed": winner.seed,
            "board": board,
            "results": results,
            "frames": frames,
            "attempts": attempts,
            "improved": improved,
        }

    def progress(self, cfg, stage, i, knots):
        trace = swing.rollout(cfg, knots[None], swing.STRIDE)[:, :, 0]
        amps = np.interp(
            np.arange(len(trace)) * swing.STRIDE,
            np.arange(len(knots)) * swing.INTERVAL,
            knots,
        )
        self.latest = stage | {
            "iteration": i,
            "frames": np.column_stack([trace, amps]).tolist(),
        }
