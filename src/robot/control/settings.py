"""Teleop settings that the dashboard can change while the control loop runs.

The command line gives the starting values. `update` validates a change from the
dashboard and swaps in a new `Settings`, which the loop picks up on its next cycle.
See settings.md.
"""

import threading
from collections.abc import Mapping
from dataclasses import asdict, dataclass, replace
from typing import Any

MAX_FADE = 10.0  # seconds of history kept for live changes

# Field -> (lowest, highest) allowed.
RANGES = {
    "fps": (1, 200),
    "load_limit": (0, 100),
    "grip_limit": (0, 100),
    "stall_time": (0, 2),
    "fade_time": (0.1, MAX_FADE),
}


@dataclass(frozen=True)
class Settings:
    fps: int  # control loop rate, Hz
    load_limit: float  # % of torque limit each joint is held under, 0 disables
    grip_limit: float | None  # % for the gripper, None to use load_limit
    stall_time: float = 0.25  # s a joint may push over its limit unmoving before held
    reach_line: bool = False
    tip_trail: bool = False
    fade_time: float = 1.0
    leader_arm: bool | None = None  # unavailable outside arm simulation

    zone_metric: str | None = None
    zone_pose: str = "Extended"

    def to_dict(self) -> dict[str, Any]:
        values = asdict(self)
        if self.leader_arm is None:
            del values["leader_arm"]
        if self.zone_metric is None:
            del values["zone_metric"], values["zone_pose"]
        return values


class LiveSettings:
    def __init__(self, initial: Settings) -> None:
        self.current = initial
        self._lock = threading.Lock()

    def update(self, changes: Mapping[str, Any]) -> Settings:
        """Apply `changes` (JSON from the dashboard), or raise ValueError/TypeError saying why not."""
        values: dict[str, Any] = {}
        for name, value in changes.items():
            if name in ("zone_metric", "zone_pose"):
                if self.current.zone_metric is None:
                    raise ValueError("Zone colors require sim --robot arm")
                choices = (
                    ("materials", "parts", "mass", "pan", "shoulder", "elbow")
                    if name == "zone_metric"
                    else ("Extended", "Bent")
                )
                if value not in choices:
                    raise ValueError(f"Invalid {name}")
                values[name] = value
                continue
            if name in ("reach_line", "tip_trail", "leader_arm"):
                if name == "leader_arm" and self.current.leader_arm is None:
                    raise ValueError("Leader arm requires sim --robot arm")
                if not isinstance(value, bool):
                    raise TypeError(f"{name} must be a boolean")
                values[name] = value
                continue
            if name not in RANGES:
                raise ValueError(f"unknown setting {name!r}")
            if name == "grip_limit" and value is None:
                values[name] = None
                continue
            if isinstance(value, bool) or not isinstance(value, int | float):
                raise TypeError(f"{name} must be a number")
            low, high = RANGES[name]
            if not low <= value <= high:
                raise ValueError(f"{name} must be between {low} and {high}")
            values[name] = round(value) if name == "fps" else float(value)
        with self._lock:
            self.current = replace(self.current, **values)
            return self.current
