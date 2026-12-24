"""Machine-local hanging sweep settings. No USB access or motion commands."""

import hashlib
import json
import os
import tempfile
import threading
import tomllib
from pathlib import Path

from robot import firmware_limits
from robot.dashboard.motor_policy import integer, section
from robot.xdrive import require

CONFIG = Path("motor-control/learning.toml")
_LOCK = threading.Lock()
# Label and USB resolution. Each value only needs to be positive, apart from
# the hardware ceilings in CEILINGS and the fit's own settings in motor.toml.
FIELDS = {
    "duration_ms": ("Duration · ms", 1),
    "sample_hz": ("Recording · Hz", 1),
    "start_hz": ("Start · Hz", 0.001),
    "end_hz": ("End · Hz", 0.001),
    "fade_ms": ("Fade each end · ms", 1),
    "amplitude_a": ("Excitation · A", 0.001),
    "centering_a_rad": ("Centering · A/rad", 0.001),
    "damping_a_rad_s": ("Damping · A·s/rad", 0.001),
    "peak_ma": ("Peak · mA", 1),
    "sustained_ma": ("Sustained · mA", 1),
    "speed_rpm": ("Speed trip · rpm", 0.001),
    "travel_deg": ("Travel trip · °", 0.001),
    "upper_stop_deg": ("Upper link stop · °", 0.001),
    "axis_v": ("Each axis · V", 0.001),
    "min_span_deg": ("Fit span · °", 0.01),
    "holdout_ms": ("Validation · ms", 1),
}
ZERO_OK = {"amplitude_a", "centering_a_rad", "damping_a_rad_s"}
# limits.toml key and its divisor to the setting's display units.
CEILINGS = {
    "peak_ma": ("protection.max_current_ma", 1),
    "sustained_ma": ("protection.max_current_ma", 1),
    "axis_v": ("protection.max_axis_mv", 1000),
}


def host(motor, pendulum):
    """Dashboard-side Learn links settings: motor.toml [learning] plus defaults."""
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
    return motor | {"defaults": motor["defaults"] | pendulum}


def fields(settings):
    """Label, lowest, highest (None for none) and step, plus the capping key."""
    rates = firmware_limits.learn_rates()
    out = {}
    for key, (label, step) in FIELDS.items():
        low, high, path = (0 if key in ZERO_OK else step), None, None
        if key in CEILINGS:
            path, scale = CEILINGS[key]
            high = firmware_limits.key(path)
            high = high / scale if scale != 1 else high
        elif key == "sample_hz":
            low, high = min(rates), max(rates)
        elif key == "min_span_deg":
            low = settings["min_span_floor_deg"]
        elif key == "holdout_ms":
            low = settings["min_holdout_ms"]
        out[key] = (label, low, high, step, path)
    return out


def validate(values, settings):
    spec = fields(settings)
    require(
        isinstance(values, dict) and values.keys() == spec.keys(),
        "Expected a complete Learn links profile.",
    )
    out = {}
    for key, (label, low, high, step, path) in spec.items():
        v = values[key]
        require(type(v) in (int, float), f"Enter a number for {label}.")
        require(v >= low, f"{label} = {v:g} must be at least {low:g}.")
        if high is not None:
            require(
                v <= high,
                f"{label} = {v:g} exceeds the hardware limit {path} = {high:g} "
                f"in {firmware_limits.NAME}.",
            )
        if step >= 1:
            require(int(v) == v, f"Enter a whole number for {label}.")
            out[key] = int(v)
        else:
            scale = round(1 / step)
            out[key] = integer(v, scale) / scale
    lim = firmware_limits.load()
    ms = out["duration_ms"]
    require(
        firmware_limits.learn_rate(out["sample_hz"]),
        f"Choose a recording rate from {firmware_limits.learn_rates()} Hz.",
    )
    require(
        ms * out["sample_hz"] <= lim["trace"]["samples"] * 1000,
        "Choose a lower recording rate or shorter duration "
        f"({lim['trace']['samples']} trace samples).",
    )
    require(
        out["holdout_ms"] <= ms - settings["min_fit_ms"],
        f"Leave at least motor.toml learning.min_fit_ms = {settings['min_fit_ms']} ms for fitting.",
    )
    require(
        out["min_span_deg"] <= 2 * out["travel_deg"],
        "Fit span exceeds the full travel range.",
    )
    require(
        out["sustained_ma"] <= out["peak_ma"], "Sustained current must fit the peak."
    )
    return out


def profile(values, settings):
    v = validate(values, settings)
    volts = integer(v["axis_v"], 1000)
    fixed = {
        "ms": v["duration_ms"],
        "ma": v["peak_ma"],
        "sustain": v["sustained_ma"],
        "mrpm": integer(v["speed_rpm"], 1000),
        "travel": integer(v["travel_deg"], 1000),
        "mv": volts,
        "md": volts,
    }
    extra = [
        integer(v[key], 1000)
        for key in (
            "start_hz",
            "end_hz",
            "amplitude_a",
            "centering_a_rad",
            "damping_a_rad_s",
        )
    ]
    extra.extend([v["fade_ms"], v["sample_hz"], integer(v["upper_stop_deg"], 1000)])
    return {
        "values": v,
        "fixed": fixed,
        "suffix": " ".join(map(str, extra)),
        "version": hashlib.sha256(json.dumps(v, sort_keys=True).encode()).hexdigest(),
    }


def load(settings):
    try:
        data = tomllib.loads(CONFIG.read_text())
    except FileNotFoundError:
        return profile(settings["defaults"], settings)
    require(data.keys() == {"learning"}, "Check learning.toml sections.")
    # Settings added since the file was saved take their defaults.
    values = settings["defaults"] | {
        k: v for k, v in data["learning"].items() if k in FIELDS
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
