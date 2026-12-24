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
# Label, USB resolution, the limits.toml key that bounds each value, and the
# divisor from that key's USB units to the setting's display units.
FIELDS = {
    "duration_ms": ("Duration · ms", 1, "learn.duration_ms", 1),
    "sample_hz": ("Recording · Hz", 1, "learn.sample_rates_hz", 1),
    "start_hz": ("Start · Hz", 0.001, "learn.start_mhz", 1000),
    "end_hz": ("End · Hz", 0.001, "learn.end_mhz", 1000),
    "fade_ms": ("Fade each end · ms", 1, "learn.fade_ms_min", 1),
    "amplitude_a": ("Excitation · A", 0.001, "learn.amplitude_ma", 1000),
    "centering_a_rad": ("Centering · A/rad", 0.001, "learn.centering_ma_rad", 1000),
    "damping_a_rad_s": ("Damping · A·s/rad", 0.001, "learn.damping_ma_s_rad", 1000),
    "peak_ma": ("Peak · mA", 1, "learn.peak_ma", 1),
    "sustained_ma": ("Sustained · mA", 1, "learn.sustained_ma", 1),
    "speed_rpm": ("Speed trip · rpm", 0.001, "learn.speed_mrpm", 1000),
    "travel_deg": ("Travel trip · °", 0.001, "learn.travel_mdeg", 1000),
    "axis_v": ("Each axis · V", 0.001, "learn.axis_mv", 1000),
    "min_span_deg": ("Fit span · °", 0.01, None, 1),
    "holdout_ms": ("Validation · ms", 1, None, 1),
}
# Learn-mode ceilings sit above the general RUN minimum for the same quantity.
FLOORS = {
    "peak_ma": "run.peak_ma",
    "sustained_ma": "run.sustained_ma",
    "speed_rpm": "run.speed_mrpm",
    "travel_deg": "run.travel_mdeg",
    "axis_v": "run.axis_mv",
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
    """Label, lowest, highest and step of each value, plus the key that sets it."""
    lim = firmware_limits.load()
    learn, longest = lim["learn"], lim["learn"]["duration_ms"][1]
    out = {}
    for key, (label, step, path, scale) in FIELDS.items():
        if key == "duration_ms":
            step = learn["duration_step_ms"]
        if key == "sample_hz":
            rates = learn["sample_rates_hz"]
            low, high = min(rates), max(rates)
        elif key == "fade_ms":
            low, high = learn["fade_ms_min"], longest // 2
        elif key == "min_span_deg":
            # Both directions of the travel trip.
            low = settings["min_span_floor_deg"]
            high = 2 * learn["travel_mdeg"] / 1000
            path = "learn.travel_mdeg"
        elif key == "holdout_ms":
            low, high = settings["min_holdout_ms"], longest - settings["min_fit_ms"]
            path = "learn.duration_ms"
        else:
            value = firmware_limits.key(path)
            low, high = value if isinstance(value, list) else (None, value)
            if low is None:
                low = firmware_limits.key(FLOORS[key])[0]
            if scale != 1:
                low, high = low / scale, high / scale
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
        where = (
            f" The firmware sets this through {path} in {firmware_limits.NAME}."
            if path
            else ""
        )
        require(
            low <= v <= high, f"{label} = {v:g} is outside {low:g}–{high:g}.{where}"
        )
        if step >= 1:
            require(int(v) == v and int(v) % step == 0, f"Check step for {label}.")
            out[key] = int(v)
        else:
            scale = round(1 / step)
            out[key] = integer(v, scale) / scale
    lim = firmware_limits.load()
    ms = out["duration_ms"]
    require(
        out["sample_hz"] in lim["learn"]["sample_rates_hz"],
        "Choose one of the firmware's learn.sample_rates_hz.",
    )
    require(
        ms % lim["learn"]["duration_step_ms"] == 0,
        f"Duration must be a multiple of learn.duration_step_ms in {firmware_limits.NAME}.",
    )
    require(
        ms * out["sample_hz"] <= lim["trace"]["samples"] * 1000,
        "Choose a lower recording rate or shorter duration "
        f"({lim['trace']['samples']} trace samples).",
    )
    require(out["start_hz"] < out["end_hz"], "End frequency must exceed start.")
    require(out["fade_ms"] * 2 <= ms, "Fades overlap. Shorten the fade.")
    require(
        out["holdout_ms"] <= ms - settings["min_fit_ms"],
        f"Leave at least motor.toml learning.min_fit_ms = {settings['min_fit_ms']} ms for fitting.",
    )
    require(
        out["min_span_deg"] <= 2 * out["travel_deg"],
        "Fit span exceeds the full travel range.",
    )
    require(
        max(out["sustained_ma"], integer(out["amplitude_a"], 1000)) <= out["peak_ma"],
        "Excitation and sustained current must fit the peak.",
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
    extra.extend([v["fade_ms"], v["sample_hz"]])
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
    try:
        return profile(data["learning"], settings)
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
