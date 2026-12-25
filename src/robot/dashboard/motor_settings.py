"""Shared motor page defaults. Never open USB or persist a run request here."""

import json
import os
import tempfile
from copy import deepcopy
from pathlib import Path

from robot import protocol
from robot.dashboard import motor_schema
from robot.dashboard.motor_fields import renamed
from robot.xdrive import require

CONFIG = Path("motor-control/config.json")


# A constant target saved before formulas became the only input. Its wire
# scale is still in protocol.toml, since editing that file needs a reflash.
CONSTANTS = {"torque": "torque", "velocity": "target_speed", "position": "move"}
MA = 1000  # unit: mA per A


def upgrade(data, schema):
    """Carry known settings from an older file onto today's shape."""
    require(isinstance(data, dict), "Invalid settings")
    result = deepcopy(schema["defaults"])
    shared, modes = data.get("shared"), data.get("modes")
    require(isinstance(shared, dict) and isinstance(modes, dict), "Invalid settings")
    for key, value in renamed(shared).items():
        if key in result["shared"]:
            result["shared"][key] = value
    for name, saved in modes.items():
        require(isinstance(saved, dict), f"Invalid {name} fields")
        saved = renamed(saved, name)
        for key in result["modes"].get(name, {}):
            result["modes"][name][key] = saved.get(key, result["modes"][name][key])
        key = CONSTANTS.get(name)
        if saved.get(key):
            units = MA if name == "torque" else protocol.scale(key)
            result["formulas"][name]["text"] = f"{saved[key] / units:g}"
    result["formulas"] |= {
        # Drafts from before Loop play once.
        name: result["formulas"][name] | draft
        for name, draft in data.get("formulas", {}).items()
        if name in result["formulas"]
    }
    if data.get("mode") in schema["modes"]:
        result["mode"] = data["mode"]
    return result


def load():
    try:
        raw = CONFIG.read_bytes()
    except FileNotFoundError:
        return None
    schema = motor_schema.load()
    data = upgrade(json.loads(raw), schema)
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
