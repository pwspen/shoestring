"""Read-only trajectory playground. No motor session or command path."""

import threading

import numpy as np

from robot.control import balance_design, swing
from robot.dashboard import hardware, motor_schema
from robot.xdrive import require


class Planner:
    def __init__(self):
        self.lock = threading.Lock()
        self.latest = {}

    def run(self, data):
        require(
            data in ({"optimize": True}, {"optimize": False}),
            "Choose replay or optimization.",
        )
        # Balance can request its score while the planner is open. Wait for
        # the cached plan on reads, but never queue a second optimization.
        require(
            self.lock.acquire(blocking=not data["optimize"]),
            "A search is already running.",
        )
        try:
            self.latest = {}
            raw = motor_schema.BALANCE_PATH.read_bytes()
            rig = motor_schema.load()["hardware"]
            require(
                rig["kind"] == hardware.PENDULUM,
                "Install a double pendulum in Motor control to plan for it.",
            )
            values = rig["values"] if rig["values"] != rig["design"] else None
            cfg, _ = balance_design.assembly(raw, values)
            info = {
                "name": rig["name"],
                "lower": rig["values"]["lower_mm"],
                "upper": rig["values"]["upper_mm"],
                "stride": swing.STRIDE,
                "catch": swing.SWING_MS,
                "trials": cfg["simulation"]["trials"],
            }

            def progress(i, knots):
                trace = swing.rollout(cfg, knots[None], swing.STRIDE)[:, :, 0]
                amps = np.interp(
                    np.arange(len(trace)) * swing.STRIDE,
                    np.arange(len(knots)) * swing.INTERVAL,
                    knots,
                )
                self.latest = info | {
                    "iteration": i,
                    "frames": np.column_stack([trace, amps]).tolist(),
                }

            if data["optimize"]:
                knots = swing.search(cfg, progress)
                _, results, frames = swing.evaluate(cfg, knots)
            else:
                _, results, frames = balance_design.plan(raw, values)
            require(
                motor_schema.load()["hardware"]["version"] == rig["version"],
                "Hardware changed. Reload the planner.",
            )
            return info | {
                "results": results,
                "frames": frames,
                "version": rig["version"],
            }
        except (ArithmeticError, np.linalg.LinAlgError) as exc:
            raise ValueError("Check the model parameters and drive limits.") from exc
        finally:
            self.latest = {}
            self.lock.release()
