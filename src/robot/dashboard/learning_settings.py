"""Machine-local hanging sweep settings. No USB access or motion commands."""

import hashlib
import json
import os
import tempfile
import threading
import tomllib
from pathlib import Path

from robot.dashboard.motor_policy import integer
from robot.xdrive import require

CONFIG = Path("motor-control/learning.toml")
_LOCK = threading.Lock()
RATES = (100, 200, 250, 500, 1000)
# Display units. Coarser rates allow longer sweeps in the same trace RAM.
FIELDS = {
    "duration_ms": ("Duration · ms", 2000, 40000, 100),
    "sample_hz": ("Recording · Hz", 100, 1000, 1),
    "start_hz": ("Start · Hz", 0.1, 4, 0.001),
    "end_hz": ("End · Hz", 0.1, 4, 0.001),
    "fade_ms": ("Fade each end · ms", 50, 20000, 1),
    "amplitude_a": ("Excitation · A", 0.001, 0.18, 0.001),
    "centering_a_rad": ("Centering · A/rad", 0.001, 3, 0.001),
    "damping_a_rad_s": ("Damping · A·s/rad", 0.001, 0.4, 0.001),
    "peak_ma": ("Peak · mA", 50, 200, 1),
    "sustained_ma": ("Sustained · mA", 1, 100, 1),
    "speed_rpm": ("Speed trip · rpm", 0.1, 10, 0.001),
    "travel_deg": ("Travel trip · °", 0.1, 9, 0.001),
    "axis_v": ("Each axis · V", 0.1, 1, 0.001),
    "min_span_deg": ("Fit span · °", 0.1, 18, 0.01),
    "holdout_ms": ("Validation · ms", 500, 38500, 1),
}


def validate(values):
    require(
        isinstance(values, dict) and values.keys() == FIELDS.keys(),
        "Expected a complete Learn links profile.",
    )
    out = {}
    for key, (label, low, high, step) in FIELDS.items():
        v = values[key]
        require(
            type(v) in (int, float) and low <= v <= high,
            f"Check {label} ({low}–{high}).",
        )
        if step >= 1:
            require(int(v) == v and int(v) % step == 0, f"Check step for {label}.")
            out[key] = int(v)
        else:
            scale = round(1 / step)
            out[key] = integer(v, scale) / scale
    ms = out["duration_ms"]
    require(
        out["sample_hz"] in RATES and ms * out["sample_hz"] <= 4096000,
        "Choose a lower recording rate or shorter duration.",
    )
    require(out["start_hz"] < out["end_hz"], "End frequency must exceed start.")
    require(out["fade_ms"] * 2 <= ms, "Fades overlap. Shorten the fade.")
    require(out["holdout_ms"] <= ms - 1500, "Leave at least 1500 ms for fitting.")
    require(
        out["min_span_deg"] <= 2 * out["travel_deg"],
        "Fit span exceeds the full travel range.",
    )
    require(
        max(out["sustained_ma"], integer(out["amplitude_a"], 1000)) <= out["peak_ma"],
        "Excitation and sustained current must fit the peak.",
    )
    return out


def profile(values):
    v = validate(values)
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


def load(defaults):
    try:
        data = tomllib.loads(CONFIG.read_text())
    except FileNotFoundError:
        return profile(defaults)
    require(data.keys() == {"learning"}, "Check learning.toml sections.")
    return profile(data["learning"])


def save(data, defaults):
    require(isinstance(data, dict), "Expected Learn links settings.")
    new = profile(data.get("values"))
    with _LOCK:
        require(
            load(defaults)["version"] == data.get("version"),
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
