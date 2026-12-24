"""Local pendulum inputs and the last verified installation for those values."""

import hashlib
import json
import os
import tempfile
from pathlib import Path

from robot.control import pendulum_rig
from robot.dashboard.motor_fields import RIG
from robot.xdrive import require

CONFIG = Path("motor-control/rig.json")


def profile(design, data):
    require(isinstance(data, dict), "Expected a rig profile.")
    values, measured = data.get("values"), data.get("measured")
    require(
        isinstance(values, dict) and values.keys() == design.keys(),
        "Expected all physical parameters.",
    )
    require(
        isinstance(measured, list)
        and all(isinstance(k, str) and k in design for k in measured),
        "Check measured fields.",
    )
    try:
        pendulum_rig.validate(values)
    except ArithmeticError as exc:
        raise ValueError("Check physical parameter magnitudes.") from exc
    snapshot = {
        "values": {k: float(v) for k, v in values.items()},
        "measured": sorted(set(measured)),
    }
    version = hashlib.sha256(
        json.dumps([design, snapshot], sort_keys=True).encode()
    ).hexdigest()
    return dict(
        snapshot, version=version, design=design, fields=RIG, matches=values == design
    )


def load(cfg):
    design = pendulum_rig.physical(cfg)
    try:
        data = json.loads(CONFIG.read_bytes())
    except FileNotFoundError:
        data = {"values": design, "measured": []}
    rig = profile(design, data)
    rig["verified"] = data.get("verified")
    return rig


def save(data, current):
    """Caller holds the motor session lock and has checked for disconnection."""
    require(
        isinstance(data, dict) and current["version"] == data.get("version"),
        "Rig changed elsewhere. Reload before editing.",
    )
    new = profile(current["design"], data)
    if new["values"] == current["values"] or current.get("verified") == "pending":
        new["verified"] = current.get("verified")
    write(new)
    return new


def record_verification(rig, design):
    current = profile(rig["design"], json.loads(CONFIG.read_bytes()))
    require(current["version"] == rig["version"], "Rig changed during deployment.")
    write(current | {"verified": design})


def write(new):
    CONFIG.parent.mkdir(exist_ok=True, parents=True)
    with tempfile.NamedTemporaryFile(
        mode="w", dir=CONFIG.parent, prefix=".settings-", delete=False
    ) as f:
        path = Path(f.name)
        try:
            json.dump(
                {k: new.get(k) for k in ("values", "measured", "verified")}, f, indent=2
            )
            f.flush()
            os.fsync(f.fileno())
            path.replace(CONFIG)
        finally:
            path.unlink(missing_ok=True)
