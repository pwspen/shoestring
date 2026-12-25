"""Shared motor page defaults. Never open USB or persist a run request here."""

import json
import os
import tempfile
from copy import deepcopy
from pathlib import Path

from robot.dashboard import motor_schema
from robot.xdrive import require

CONFIG = Path("motor-control/config.json")


def carry(data, schema):
    """Keep every saved value that still exists. The rest take defaults."""
    require(isinstance(data, dict), "Invalid settings")
    result = deepcopy(schema["defaults"])

    def known(saved, target):
        require(isinstance(saved, dict), "Invalid settings")
        target.update({key: saved[key] for key in target.keys() & saved.keys()})

    known(data.get("shared"), result["shared"])
    for section in ("modes", "formulas"):
        saved = data.get(section, {})
        require(isinstance(saved, dict), "Invalid settings")
        for name in result[section].keys() & saved.keys():
            known(saved[name], result[section][name])
    if data.get("mode") in schema["modes"]:
        result["mode"] = data["mode"]
    return result


def load():
    try:
        raw = CONFIG.read_bytes()
    except FileNotFoundError:
        return None
    schema = motor_schema.load()
    data = carry(json.loads(raw), schema)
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
