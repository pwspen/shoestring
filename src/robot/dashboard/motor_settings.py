"""Shared motor page defaults. Never open USB or persist a run request here."""

import json
import os
import tempfile
from copy import deepcopy
from pathlib import Path

from robot.dashboard import motor_schema
from robot.dashboard.motor_fields import ORDINARY, renamed, scale
from robot.xdrive import require

CONFIG = Path("motor-control/config.json")


def migrate(data, schema):
    """Import the previous three-target bench file once, on read."""
    result = deepcopy(schema["defaults"])
    modes = result["modes"]
    require(
        type(data.get("mode")) is int
        and 0 <= data["mode"] < 3
        and "accel" in data
        and isinstance(data["goals"], list)
        and len(data["goals"]) == 3,
        "Invalid old mode settings",
    )
    result["mode"] = ORDINARY[data["mode"]]
    for key, value in renamed(data).items():
        if key in result["shared"] and key != "b0":
            result["shared"][key] = value
    for name, goal in zip(ORDINARY[:3], data["goals"], strict=True):
        modes[name][schema["modes"][name]["target"]] = goal
    for name in ("torque", "position", "impedance"):
        modes[name]["speed"] = data["mrpm"]
    modes["velocity"]["speed"] = data.get("velocity_mrpm", modes["velocity"]["speed"])
    for name in ("position", "impedance", "gravity"):
        modes[name]["travel"] = data["travel"]
    modes["gravity"]["snap_speed"] = data["mrpm"]
    return result


def upgrade(data):
    """Rename settings saved before motor_fields.py declared one name each."""
    if isinstance(data.get("shared"), dict):
        data["shared"] = renamed(data["shared"])
    if isinstance(data.get("modes"), dict):
        data["modes"] = {
            name: renamed(values, name) if isinstance(values, dict) else values
            for name, values in data["modes"].items()
        }
    return data


def share_ramp(data, review):
    """Consolidate the old per-mode ramps before filling in missing profiles."""
    shared, modes = data.get("shared"), data["modes"]
    if not isinstance(shared, dict) or "ramp" in shared:
        return
    velocity = modes.get("velocity")
    if not isinstance(velocity, dict) or "ramp" not in velocity:
        return  # validate_preferences reports the incomplete settings
    ramp = shared["ramp"] = velocity.pop("ramp")
    require(type(ramp) is int, "Invalid velocity ramp")
    units = scale("ramp")
    conflicts = []
    for key, label in (("gravity", "Gravity sweep"), ("oscillate", "Oscillate")):
        profile = modes.get(key)
        if isinstance(profile, dict) and "ramp" in profile:
            previous = profile.pop("ramp")
            require(type(previous) is int, f"Invalid {key} ramp")
            if previous != ramp:
                conflicts.append(f"{label} used {previous / units:g} rpm/s")
    if conflicts:
        review.append(
            f"Review shared Ramp before running. Velocity supplied {ramp / units:g} rpm/s. "
            + ". ".join(conflicts)
        )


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
    review = []
    if isinstance(data, dict) and isinstance(data.get("modes"), dict):
        data = upgrade(data)
        share_ramp(data, review)
        for name in ("oscillate", "learn", "balance"):
            data["modes"].setdefault(name, schema["defaults"]["modes"][name])
        gravity = data["modes"].get("gravity")
        if isinstance(gravity, dict):
            # Old dwell excluded travel time and cannot be used as a period.
            gravity.pop("dwell", None)
            gravity.setdefault(
                "snap_period", schema["defaults"]["modes"]["gravity"]["snap_period"]
            )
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
