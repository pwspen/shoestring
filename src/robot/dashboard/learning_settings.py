"""Machine-local hanging sweep settings. No USB access or motion commands."""

import hashlib
import json
import os
import tempfile
import threading
import tomllib
from pathlib import Path

from robot import firmware_limits, protocol
from robot.dashboard.motor_fields import LEARN, describe, renamed
from robot.dashboard.motor_policy import integer, section
from robot.xdrive import require

CONFIG = Path("motor-control/learning.toml")
_LOCK = threading.Lock()


def host(motor, pendulum):
    """Dashboard-side Learn links settings: motor.toml [learning] plus defaults.

    pendulum.toml keeps its design-study names. They are renamed here."""
    section(
        {"learning": motor},
        "learning",
        "min_fit_ms min_holdout_ms",
        "min_span_floor_deg",
        "defaults fit_max",
    )
    section(
        {"fit_max": motor["fit_max"]},
        "fit_max",
        "",
        "inertia_ratio drag_nm hinge_damping_nm_s bias_nm",
    )
    defaults = renamed(pendulum) | motor["defaults"]
    unknown = defaults.keys() - set(LEARN)
    require(not unknown, f"Unknown Learn links defaults {sorted(unknown)}")
    return motor | {"defaults": {key: defaults[key] for key in LEARN}}


def fields(settings):
    """Each Learn links field as the page uses it, with its derived range."""
    out = {name: describe(name) for name in LEARN}
    rates = firmware_limits.learn_rates()
    out["sample_rate"] |= {"min": min(rates), "max": max(rates), "choices": rates}
    out["min_span"]["min"] = settings["min_span_floor_deg"]
    out["holdout"]["min"] = settings["min_holdout_ms"]
    return out


def validate(values, settings):
    spec = fields(settings)
    require(
        isinstance(values, dict) and values.keys() == spec.keys(),
        "Expected a complete Learn links profile.",
    )
    out = {}
    for key, field in spec.items():
        v = values[key]
        require(type(v) in (int, float), f"Enter a number for {key}.")
        require(v >= field["min"], f"{key} = {v:g} must be at least {field['min']:g}.")
        if field["max"] is not None:
            require(
                v <= field["max"],
                f"{key} = {v:g} exceeds the hardware limit {field['ceiling']} = "
                f"{field['max']:g} in {firmware_limits.NAME}.",
            )
        step = field["step"]
        if step >= 1:
            require(int(v) == v, f"Enter a whole number for {key}.")
            out[key] = int(v)
        else:
            per = round(1 / step)
            out[key] = integer(v, per) / per
    lim = firmware_limits.load()
    ms = out["duration"]
    require(
        firmware_limits.learn_rate(out["sample_rate"]),
        f"Choose a sample_rate from {firmware_limits.learn_rates()} Hz.",
    )
    require(
        ms * out["sample_rate"] <= lim["trace"]["samples"] * 1000,
        "Choose a lower sample_rate or shorter duration "
        f"({lim['trace']['samples']} trace samples).",
    )
    require(
        out["holdout"] <= ms - settings["min_fit_ms"],
        f"Leave at least motor.toml learning.min_fit_ms = {settings['min_fit_ms']} ms for fitting.",
    )
    require(out["min_span"] <= 2 * out["travel"], "min_span exceeds twice travel.")
    require(out["sustained"] <= out["peak"], "sustained must fit the peak.")
    return out


def profile(values, settings):
    v = validate(values, settings)
    volts = integer(v["axis_voltage"], protocol.scale("q_voltage"))
    fixed = {
        "duration": v["duration"],
        "peak": v["peak"],
        "sustained": v["sustained"],
        "speed": integer(v["speed"], protocol.scale("speed")),
        "travel": integer(v["travel"], protocol.scale("travel")),
        "q_voltage": volts,
        "d_voltage": volts,
    }
    wire = {
        key: integer(v[key], protocol.scale(key)) for key in protocol.fields("learn")
    }
    return {
        "values": v,
        "fixed": fixed,
        "suffix": protocol.encode("learn", wire),
        "version": hashlib.sha256(json.dumps(v, sort_keys=True).encode()).hexdigest(),
    }


def load(settings):
    try:
        data = tomllib.loads(CONFIG.read_text())
    except FileNotFoundError:
        return profile(settings["defaults"], settings)
    require(data.keys() == {"learning"}, "Check learning.toml sections.")
    # Older names are renamed. Settings added since the file was saved take
    # their defaults.
    values = settings["defaults"] | {
        k: v for k, v in renamed(data["learning"]).items() if k in LEARN
    }
    try:
        return profile(values, settings)
    except ValueError as exc:
        raise ValueError(f"{CONFIG.name}: {exc}") from exc


def save(data, settings):
    require(isinstance(data, dict), "Expected Learn links settings.")
    new = profile(data.get("values"), settings)
    with _LOCK:
        require(
            load(settings)["version"] == data.get("version"),
            "Learn links changed elsewhere. Reload before editing.",
        )
        CONFIG.parent.mkdir(exist_ok=True, parents=True)
        with tempfile.NamedTemporaryFile(
            mode="w", dir=CONFIG.parent, prefix=".settings-", delete=False
        ) as stream:
            path = Path(stream.name)
            try:
                stream.write("[learning]\n")
                for key, value in new["values"].items():
                    stream.write(f"{key} = {value}\n")
                stream.flush()
                os.fsync(stream.fileno())
                path.replace(CONFIG)
            finally:
                path.unlink(missing_ok=True)
    return new
