"""Shared motor page defaults. Never open USB or persist a run request here."""

import json
import os
import tempfile
from copy import deepcopy
from pathlib import Path

from robot.dashboard import motor_schema
from robot.xdrive import require

CONFIG = Path("motor-control/config.json")


def migrate(data, schema):
    """Import the previous three-target bench file once, on read."""
    result = deepcopy(schema["defaults"])
    modes = result["modes"]
    require(
        type(data.get("mode")) is int
        and 0 <= data["mode"] < 3
        and isinstance(data["goals"], list)
        and len(data["goals"]) == 3,
        "Invalid old mode settings",
    )
    result["mode"] = motor_schema.MODES[data["mode"]]
    for key in result["shared"]:
        if key in data and key != "b0":
            result["shared"][key] = data[key]
    for name, goal in zip(motor_schema.MODES[:3], data["goals"], strict=True):
        modes[name][schema["modes"][name]["target"]] = goal
    for name in ("torque", "position", "impedance"):
        modes[name]["mrpm"] = data["mrpm"]
    modes["velocity"]["mrpm"] = data.get("velocity_mrpm", modes["velocity"]["mrpm"])
    modes["velocity"]["accel"] = data["accel"]
    for name in ("position", "impedance", "gravity"):
        modes[name]["travel"] = data["travel"]
    modes["gravity"]["up-speed"] = data["mrpm"]
    return result


def load():
    try:
        raw = CONFIG.read_bytes()
    except FileNotFoundError:
        return None
    schema = motor_schema.load()
    data = json.loads(raw)
    if isinstance(data, dict) and "goals" in data:
        try:
            data = migrate(data, schema)
        except KeyError as exc:
            raise ValueError("Incomplete old settings") from exc
    if isinstance(data, dict) and isinstance(data.get("modes"), dict):
        data["modes"].setdefault("oscillate", schema["defaults"]["modes"]["oscillate"])
        data["modes"].setdefault("learn", schema["defaults"]["modes"]["learn"])
        data["modes"].setdefault("balance", schema["defaults"]["modes"]["balance"])
        gravity = data["modes"].get("gravity")
        if isinstance(gravity, dict):
            # Old dwell excluded travel time and cannot be used as a period.
            gravity.pop("dwell", None)
            gravity.setdefault(
                "period", schema["defaults"]["modes"]["gravity"]["period"]
            )
    review = []
    motor_schema.validate_preferences(data, schema, review)
    if review:
        return {"review": ". ".join(review), "settings": data}
    return data


def save(data):
    payload = (
        json.dumps(
            motor_schema.validate_preferences(data, motor_schema.load()),
            indent=2,
            allow_nan=False,
        )
        + "\n"
    )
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
