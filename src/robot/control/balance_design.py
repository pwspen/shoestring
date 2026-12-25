"""Compile the configured fit-kit geometry into the XDrive swing-up and balance controller."""

import argparse
import json
import tomllib
import zlib
from functools import lru_cache
from pathlib import Path

import numpy as np

from robot import firmware_limits
from robot.control import pendulum as p
from robot.control import pendulum_rig, swing

OUTPUT = Path("firmware/rust/src/balance_coefficients.rs")


def identity(raw, values=None, knots=None, balance_ms=None, *, legacy=False):
    if values is not None:
        raw += json.dumps(values, sort_keys=True, allow_nan=False).encode()
    # Keep v2 IDs reproducible for saved plan lookup and offline comparisons.
    if knots is not None:
        raw += b"/current/" + json.dumps(knots, allow_nan=False).encode()
    if balance_ms is not None:
        raw += f"/balance/{balance_ms}".encode()
    return zlib.crc32((b"swing-v2" if legacy else b"swing-v3") + raw)


def assembly(raw, values=None):
    cfg = tomllib.loads(raw.decode())
    if values is not None:
        pendulum_rig.validate(values)
        for key, value in values.items():
            section = (
                "motor"
                if key in cfg["motor"]
                else "tube"
                if key == "joint_g"
                else "simulation"
                if key == "gravity"
                else "assembly"
            )
            cfg[section][key] = value
        if pendulum_rig.physical(cfg) != values:
            raise ValueError("Incomplete rig override")
    a = cfg["assembly"]
    m = cfg["motor"]
    s = cfg["simulation"]
    m.update(current_limit_a=a["current_limit_a"], slew_a_ms=a["slew_a_ms"])
    cfg["observer"]["current_correction"] = a["current_correction"]
    lim = firmware_limits.load()
    s.update(cfg["validation"], start_counts=lim["pendulum"]["zero_counts"])
    if (s["dt_ms"], m["gear"], m["rotor_counts"]) != (1, 8, 16384):
        raise ValueError("Expected 1 kHz, 8:1 and 14-bit rotor")
    if not (
        0 < m["slew_a_ms"]
        and 0 <= a["current_correction"] <= 1
        and m["nm_a"] > 0
        and m["transition_rad_s"] > 0
        and m["lag_ms"] > 0
    ):
        raise ValueError("Invalid balance tuning")
    rig = pendulum_rig.physical(cfg)
    pendulum_rig.validate(rig)
    return cfg, pendulum_rig.mechanics(rig)


@lru_cache(maxsize=12)
def planned(raw, overrides, _limits_crc, knots, balance_ms):
    cfg, _ = assembly(raw, json.loads(overrides))
    if balance_ms is not None:
        cfg = swing.timed(cfg, swing.knot_time(knots), balance_ms)
    if knots is None:
        knots = (
            swing.search(cfg, legacy=True) if overrides != "null" else swing.REFERENCE
        )
    else:
        knots = np.asarray(knots, dtype=float)
        if (
            knots.ndim != 1
            or swing.knot_time(knots) != swing.catch_time(cfg)
            or not np.isfinite(knots).all()
            or knots[0] != 0
            or knots[-1] != 0
            or np.max(np.abs(knots)) > cfg["motor"]["current_limit_a"]
        ):
            raise ValueError("Invalid saved swing current sequence.")
    return swing.evaluate(cfg, knots)


@lru_cache(maxsize=6)
def independent(raw, overrides, limits_crc, knots, balance_ms, batch):
    cfg, _ = assembly(raw, json.loads(overrides))
    if balance_ms is not None:
        cfg = swing.timed(cfg, swing.knot_time(knots), balance_ms)
    table, _, _ = planned(raw, overrides, limits_crc, knots, balance_ms)
    return swing.validate(cfg, table, batch=batch)


def plan(raw, rig=None, knots=None, balance_ms=None, *, check_batch=None):
    key = (
        raw,
        json.dumps(rig, sort_keys=True),
        firmware_limits.load()["crc"],
        knots,
        balance_ms,
    )
    table, results, frames = planned(*key)
    if check_batch is not None:
        results = results | {"Independent": independent(*key, check_batch)}
    return table, results, frames


def source(raw, rig=None, knots=None, balance_ms=None):
    cfg, params = assembly(raw, rig)
    if balance_ms is not None:
        cfg = swing.timed(cfg, swing.knot_time(knots), balance_ms)
    k = p.design(cfg, params)[0]
    m, o = cfg["motor"], cfg["observer"]
    learn = cfg["learning"]
    if not (
        min(learn["start_hz"], learn["end_hz"]) > 0
        and min(learn[k] for k in ("amplitude_a", "centering_a_rad", "damping_a_rad_s"))
        >= 0
    ):
        raise ValueError("Invalid hanging sweep in pendulum.toml [learning]")
    _, cross, inertia, _, gravity = params
    values = {
        "COUPLING": cross / inertia,
        "FREQUENCY_SQ": gravity / inertia,
        "START_HZ": learn["start_hz"],
        "END_HZ": learn["end_hz"],
        "AMPLITUDE": learn["amplitude_a"],
        "CENTERING": learn["centering_a_rad"],
        "DAMPING": learn["damping_a_rad_s"],
        "K": k,
        "DRAG": m["drag_nm"] / m["nm_a"],
        "TRANSITION": m["transition_rad_s"],
        "LAG": 1 - np.exp(-1 / m["lag_ms"]),
        "CORRECTION": o["current_correction"],
        "SLEW": m["slew_a_ms"],
    }
    lines = [
        "//! Generated by mise run balance-design. SI units, absolute angles.",
        f"pub const DESIGN: u32 = {identity(raw, rig, knots, balance_ms)};",
        f"pub const LOWER_UM: u32 = {round(cfg['assembly']['lower_mm'] * 1000)};",
        f"pub const UPPER_UM: u32 = {round(cfg['assembly']['upper_mm'] * 1000)};",
    ]
    for name, value in values.items():
        x = np.asarray(value, dtype=np.float32)
        if not np.isfinite(x).all():
            raise ValueError(name)
        ty = "[f32; 4]" if x.ndim else "f32"
        literal = "[" + ", ".join(map(str, x)) + "]" if x.ndim else str(x)
        lines.append(f"pub const {name}: {ty} = {literal};")
    table, _, _ = plan(raw, rig, knots, balance_ms)
    lines.extend(swing.firmware(cfg, params, table))
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    raw = p.CONFIG.read_bytes()
    if args.check:
        if OUTPUT.read_text() != source(raw):
            raise SystemExit("Run mise run balance-design before building")
        return
    cfg, params = assembly(raw)
    for condition in cfg["conditions"]:
        print(
            condition["name"],
            p.simulate(cfg, np.array([params]), condition, False, fuse=True)[0],
            flush=True,
        )
    print("Swing-up", plan(raw)[1])
    OUTPUT.write_text(source(raw))


if __name__ == "__main__":
    main()
