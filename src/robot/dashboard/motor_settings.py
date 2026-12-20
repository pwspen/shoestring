"""Shared motor page defaults. Never open USB or persist a run request here."""

import json
import os
import sys
import tempfile
from pathlib import Path

from robot.dashboard.motor import LADRC_BOUNDS, settings
from robot.xdrive import require

CONFIG = Path("motor-control/config.json")


def validate(data):
    require(isinstance(data, dict), "Expected a settings object")
    fields = data.copy()
    # Older shared files omit both. The motor gain is session-only.
    if LADRC_BOUNDS.keys() & fields.keys():
        for name, (low, high) in LADRC_BOUNDS.items():
            value = fields.pop(name, None)
            require(type(value) is int and low <= value <= high, f"Invalid {name}")
    if "sustain" in fields:
        hold = fields.pop("sustain")
        require(
            type(hold) is int
            and type(fields.get("ma")) is int
            and 1 <= hold <= fields["ma"],
            "Invalid sustained current",
        )
    idle = fields.pop("idle_ma", None)
    require(
        idle is None
        or (type(idle) in (float, int) and 0 <= idle <= sys.float_info.max),
        "Invalid idle current",
    )
    goals = fields.pop("goals", None)
    require(isinstance(goals, list) and len(goals) == 3, "Expected three targets")
    mode = fields.pop("mode", None)
    require(type(mode) is int and 0 <= mode <= 2, "Invalid mode")
    require("goal" not in fields and "ms" not in fields, "Unexpected command fields")
    # The velocity command uses the controller ceiling. The editable
    # speed limit is retained separately for torque and position.
    for index, goal in enumerate(goals):
        command = dict(fields, mode=index, goal=goal, ms=0)
        if index == 1 and "mrpm" in fields:
            command["mrpm"] = 60000
        settings(command, 4)
    return data


def load():
    try:
        raw = CONFIG.read_bytes()
    except FileNotFoundError:
        return None
    return validate(json.loads(raw))


def save(data):
    payload = json.dumps(validate(data), indent=2, allow_nan=False) + "\n"
    CONFIG.parent.mkdir(exist_ok=True)
    with tempfile.NamedTemporaryFile(
        dir=CONFIG.parent, prefix=".settings-", mode="w", delete=False
    ) as file:
        path = Path(file.name)
        try:
            file.write(payload)
            file.flush()
            os.fsync(file.fileno())
            path.replace(CONFIG)
        finally:
            path.unlink(missing_ok=True)
