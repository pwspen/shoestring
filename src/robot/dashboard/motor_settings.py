"""Shared motor page defaults. Never open USB or persist a run request here."""

import json
import os
import sys
import tempfile
from pathlib import Path

from robot.dashboard.motor import BOUNDS, validate_fields
from robot.xdrive import require

SHARED_BOUNDS = {k: v for k, v in BOUNDS.items() if k not in ("goal", "ms", "b0")}
CONFIG = Path("motor-control/config.json")


def validate(data):
    require(isinstance(data, dict), "Expected a settings object")
    fields = data.copy()
    idle = fields.pop("idle_ma", None)
    require(
        idle is None
        or (type(idle) in (float, int) and 0 <= idle <= sys.float_info.max),
        "Invalid idle current",
    )
    goals = fields.pop("goals", None)
    require(isinstance(goals, list) and len(goals) == 3, "Expected three targets")
    validate_fields(fields, SHARED_BOUNDS)
    # The editable speed limit applies only to torque and position.
    limits = (fields["ma"], BOUNDS["mrpm"][1], fields["travel"] - 1)
    for goal, limit in zip(goals, limits, strict=True):
        require(type(goal) is int and abs(goal) <= limit, "Invalid target")
    return data


def load():
    try:
        raw = CONFIG.read_bytes()
    except FileNotFoundError:
        return None
    data = json.loads(raw)
    if isinstance(data, dict):
        # Shared Rust settings used to include unused motion PID fields.
        for key in ("vp", "vi", "vd", "pp"):
            data.pop(key, None)
    return validate(data)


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
