"""Named hardware configurations. The installed one supplies every physical model."""

import hashlib
import json
import math
import os
import re
import tempfile
from pathlib import Path
from uuid import uuid4

from robot.control import pendulum_rig
from robot.dashboard.motor_fields import FITTED, HARDWARE, MOTOR
from robot.xdrive import require

CONFIG = Path("motor-control/hardware.json")
# The single pendulum rig saved before configurations had names.
LEGACY = Path("motor-control/rig.json")
PENDULUM = "pendulum"
NAME = 60  # unit: characters in a name
MOTOR_KEYS = [key for fields in MOTOR.values() for key in fields]
# Estimated from motion, so they can differ between runs of the same load.
ESTIMATES = {"nm_a", "drag_nm", "transition_rad_s", "bias_nm", "hinge_damping_nm_s"}
KNEE = 2 * math.pi / 30  # unit: rad/s, 2 rpm, where the low-speed drag fades
# A new configuration starts from these until its values are entered.
ROD = {
    "rod_length_mm": 300.0,
    "rod_mass_g": 100.0,
    "rod_offset_mm": 0.0,
    "tip_g": 0.0,
    "gravity": 9.80665,
}


def keys(kind):
    return [key for fields in HARDWARE[kind].fields.values() for key in fields]


def starting(kind, design):
    """Load values of a new configuration."""
    source = design if kind == PENDULUM else ROD
    return {key: source[key] for key in keys(kind)}


def mechanics(kind, values):
    """Mass matrix a, b, d and gravity g, h at the output shaft in SI units.

    A single body has only a and g.
    """
    if kind == PENDULUM:
        return tuple(map(float, pendulum_rig.mechanics(values)))
    inertia = values["rotor_kg_m2"] * values["gear"] ** 2
    if kind == "motor":
        return inertia, 0.0, 0.0, 0.0, 0.0
    length, offset = values["rod_length_mm"] / 1000, values["rod_offset_mm"] / 1000
    mass, tip = values["rod_mass_g"] / 1000, values["tip_g"] / 1000
    reach, center = length - offset, length / 2 - offset
    inertia += mass * (length**2 / 12 + center**2) + tip * reach**2
    return (
        inertia,
        0.0,
        0.0,
        values["gravity"] * (mass * center + tip * reach),
        0.0,
    )


def dynamics(setup):
    """Terms of the shaft equation. Fitted ones replace the dimensions."""
    a, b, d, g, h = mechanics(setup["kind"], setup["values"])
    return {
        "inertia": a,
        "coupling": b,
        "upper_inertia": d,
        "gravity_nm": g,
        "upper_gravity": h,
        "viscous": 0.0,
        "low_speed_nm": 0.0,
        "bias_nm": setup["values"]["bias_nm"],
    } | (setup.get("fitted") or {})


def dimensions(setup):
    """What makes two loads the same one, whatever was estimated since."""
    return {k: setup["values"][k] for k in keys(setup["kind"]) if k not in ESTIMATES}


def same_load(one, other):
    return one["kind"] == other["kind"] and dimensions(one) == dimensions(other)


def gain(kind, values):
    """Output acceleration per amp at rest. A free upper link hangs in line.

    Always from the dimensions. This sets the controller's gain, which no fit
    may change.
    """
    a, b, d, _, _ = mechanics(kind, values)
    return values["nm_a"] / (a - b * b / d if d else a)


def check(kind, values, measured):
    names = [*keys(kind), *MOTOR_KEYS]
    require(
        isinstance(values, dict) and values.keys() == set(names),
        "Expected all physical parameters.",
    )
    require(
        isinstance(measured, list)
        and all(isinstance(k, str) and k in names for k in measured),
        "Check measured fields.",
    )
    try:
        pendulum_rig.check_numbers(values)
        if kind == PENDULUM:
            pendulum_rig.validate(values)
        elif kind == "rod":
            require(
                values["rod_offset_mm"] <= values["rod_length_mm"] / 2,
                "Mount the rod at or before its middle.",
            )
        speedup = gain(kind, values)
    except ArithmeticError as exc:
        raise ValueError("Check physical parameter magnitudes.") from exc
    require(math.isfinite(speedup) and speedup > 0, "Check inertia and torque.")


def check_fitted(kind, values, fitted):
    names = [key for fields in FITTED.values() for key in fields]
    require(
        isinstance(fitted, dict)
        and fitted.keys() <= set(names)
        and all(
            type(v) in (int, float)
            and math.isfinite(v)
            and (v >= 0 or key == "bias_nm")
            for key, v in fitted.items()
        ),
        "Check fitted values.",
    )
    p = dynamics({"kind": kind, "values": values, "fitted": fitted})
    require(
        p["inertia"] > 0
        and (
            kind != PENDULUM or p["inertia"] * p["upper_inertia"] > p["coupling"] ** 2
        ),
        "Fitted inertia is too small for these dimensions.",
    )


def split(values, measured, names):
    return {
        "values": {k: float(values[k]) for k in names},
        "measured": sorted(set(measured) & set(names)),
    }


def stored(design):
    """The saved configurations, or the first ones before anything is saved."""
    try:
        return json.loads(CONFIG.read_bytes())
    except FileNotFoundError:
        pass
    try:
        rig = json.loads(LEGACY.read_bytes())
    except FileNotFoundError:
        rig = {"values": design, "measured": []}
    values, measured = design | rig["values"], rig["measured"]
    return {
        "installed": PENDULUM,
        "verified": rig.get("verified"),
        "motor": split(values, measured, MOTOR_KEYS),
        "configurations": {
            PENDULUM: {"name": "Double pendulum", "kind": PENDULUM}
            | split(values, measured, keys(PENDULUM)),
            "motor": {"name": "Bare motor", "kind": "motor"} | split({}, [], []),
        },
    }


def compose(store, key, design):
    """One configuration with the shared motor constants, checked and versioned."""
    entry, motor = store["configurations"][key], store["motor"]
    kind = entry["kind"]
    require(kind in HARDWARE, "Unknown hardware kind.")
    values = entry["values"] | motor["values"]
    measured = sorted(entry["measured"] + motor["measured"])
    check(kind, values, measured)
    fitted = entry.get("fitted", {}) | motor.get("fitted", {})
    check_fitted(kind, values, fitted)
    result = {
        "id": key,
        "name": entry["name"],
        "kind": kind,
        "values": values,
        "measured": measured,
    } | ({"fitted": fitted} if fitted else {})
    text = json.dumps([design if kind == PENDULUM else None, result], sort_keys=True)
    result |= {
        "version": hashlib.sha256(text.encode()).hexdigest(),
        "gain": gain(kind, values),
        "fields": HARDWARE[kind].fields | MOTOR,
        "fitted_fields": FITTED["load"] | FITTED["motor"],
        # Only the pendulum controller is compiled for its geometry.
        "matches": kind != PENDULUM or values == design,
        "verified": store.get("verified"),
        "design": design,
    }
    return result


def load(cfg):
    design = pendulum_rig.physical(cfg)
    store = stored(design)
    require(store["installed"] in store["configurations"], "No installed hardware.")
    return compose(store, store["installed"], design) | {
        "choices": [
            {"id": key, "name": entry["name"], "kind": entry["kind"]}
            for key, entry in store["configurations"].items()
        ],
        "kinds": {
            name: {"label": kind.label, "fields": kind.fields | MOTOR}
            | {"values": starting(name, design) | store["motor"]["values"]}
            for name, kind in HARDWARE.items()
        },
    }


def snapshot(hardware):
    """What a run keeps, enough to fit it after the setup has changed."""
    return {
        key: hardware[key]
        for key in (
            "id",
            "name",
            "kind",
            "values",
            "measured",
            "fitted",
            "version",
            "gain",
        )
        if key in hardware
    }


def legacy(rig):
    """The setup of a sweep that recorded its pendulum before setups had names."""
    kind = PENDULUM
    return {"id": None, "name": "Double pendulum", "kind": kind} | {
        "gain": gain(kind, rig["values"]),
        **{key: rig.get(key) for key in ("values", "measured", "version")},
    }


def pick(cfg, key):
    """A saved configuration as a run would record it."""
    design = pendulum_rig.physical(cfg)
    store = stored(design)
    require(
        isinstance(key, str) and key in store["configurations"],
        "Hardware no longer exists. Reload.",
    )
    return snapshot(compose(store, key, design))


def edit(data, current):
    """Install, save or delete. The caller holds the motor lock, USB closed."""
    require(
        isinstance(data, dict) and current["version"] == data.get("version"),
        "Hardware changed elsewhere. Reload before editing.",
    )
    design = current["design"]
    store = stored(design)
    entries = store["configurations"]
    action, key = data.get("action"), data.get("id")
    require(
        (action == "save" and key is None) or (isinstance(key, str) and key in entries),
        "Hardware no longer exists. Reload.",
    )
    if action == "install":
        store["installed"] = key
    elif action == "delete":
        require(len(entries) > 1, "Keep at least one configuration.")
        del entries[key]
        if store["installed"] == key:
            store["installed"] = next(iter(entries))
    else:
        require(action == "save", "Unknown hardware action.")
        kind, name = data.get("kind"), data.get("name")
        require(isinstance(kind, str) and kind in HARDWARE, "Unknown hardware kind.")
        require(
            isinstance(name, str)
            and 0 < len(name.strip()) <= NAME
            and name.isprintable(),
            f"Name it in up to {NAME} characters.",
        )
        name = name.strip()
        require(
            all(other == key or e["name"] != name for other, e in entries.items()),
            "Another configuration has this name.",
        )
        require(
            key is None or entries[key]["kind"] == kind,
            "Add a new configuration to change its kind.",
        )
        values, measured = data.get("values"), data.get("measured")
        check(kind, values, measured)
        old = entries.get(key, {}) if key else {}
        kept = old.get("fitted", {})
        fitted = data.get("fitted", kept | store["motor"].get("fitted", {}))
        check_fitted(kind, values, fitted)
        loaded = {k: float(fitted[k]) for k in FITTED["load"] if k in fitted}
        # New dimensions mean another load, which the old fit did not see.
        if loaded == kept and any(
            old["values"][k] != values[k]
            for k in keys(kind)
            if old and k not in ESTIMATES
        ):
            loaded = {}
        shared = {k: float(fitted[k]) for k in FITTED["motor"] if k in fitted}
        key = key or f"{re.sub('[^a-z0-9]+', '-', name.lower())}-{uuid4().hex[:6]}"
        store["motor"] = split(values, measured, MOTOR_KEYS) | {"fitted": shared}
        entries[key] = (
            {"name": name, "kind": kind}
            | split(values, measured, keys(kind))
            | {"fitted": loaded}
        )
        store["installed"] = key
    write(store)


def record_board(hardware, verified):
    """Remember which pendulum design the board runs, or that it is unknown."""
    store = stored(hardware["design"])
    current = compose(store, store["installed"], hardware["design"])
    require(
        current["version"] == hardware["version"], "Hardware changed during deployment."
    )
    write(store | {"verified": verified})


def write(store):
    write_settings(CONFIG, store)


def write_settings(destination, store):
    destination.parent.mkdir(exist_ok=True, parents=True)
    with tempfile.NamedTemporaryFile(
        mode="w", dir=destination.parent, prefix=".settings-", delete=False
    ) as f:
        path = Path(f.name)
        try:
            json.dump(store, f, indent=2)
            f.flush()
            os.fsync(f.fileno())
            path.replace(destination)
        finally:
            path.unlink(missing_ok=True)
