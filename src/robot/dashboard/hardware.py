"""Named hardware configurations. The installed one supplies every physical model."""

import hashlib
import json
import math
import os
import re
import tempfile
import threading
from pathlib import Path
from uuid import uuid4

from robot_physics import Drag, Load

from robot import firmware_limits, protocol
from robot.dashboard.motor_fields import FITTED, HARDWARE, MOTOR
from robot.xdrive import require

CONFIG = Path("motor-control/hardware.json")
WRITING = threading.Lock()  # from reading the file to replacing it
PENDULUM = "pendulum"
NAME = 60  # unit: characters in a name
# Terms of the free link, in the order that Load takes them.
LINKS = ("coupling", "upper_inertia", "upper_gravity", "hinge_damping_nm_s")
MOTOR_KEYS = [key for fields in MOTOR.values() for key in fields]
# Estimated from motion, so they can differ between runs of the same load.
ESTIMATES = {"nm_a", "drag_nm", "transition_rad_s", "bias_nm", "hinge_damping_nm_s"}
# A new configuration starts from these until its values are entered.
STARTING_MOTOR = {
    "nm_a": 1.0,
    "rotor_kg_m2": 8e-5,
    "gear": 8.0,
    "drag_nm": 0.1,
    "transition_rad_s": 0.1,
    "bias_nm": 0.0,
}
STARTING = {
    "motor": {},
    "rod": {
        "rod_length_mm": 300.0,
        "rod_mass_g": 100.0,
        "rod_offset_mm": 0.0,
        "tip_g": 0.0,
        "gravity": 9.80665,
    },
    PENDULUM: {
        "lower_mm": 392.2,
        "upper_mm": 444.2,
        "joint_g": 40.0,
        "tip_g": 0.0,
        "lower_overhang_mm": 13.0,
        "hinge_damping_nm_s": 0.0,
        "gravity": 9.80665,
        "lower_length_mm": 457.2,
        "upper_length_mm": 457.2,
        "lower_mass_g": 125.0,
        "upper_mass_g": 125.0,
        "lower_od_mm": 38.1,
        "upper_od_mm": 38.1,
    },
}
MAY_BE_ZERO = {
    "lower_overhang_mm",
    "tip_g",
    "drag_nm",
    "hinge_damping_nm_s",
    "rod_offset_mm",
}


def keys(kind):
    return [key for fields in HARDWARE[kind].fields.values() for key in fields]


def mechanics(kind, values):
    """Mass matrix a, b, d and gravity g, h at the output shaft in SI units.

    A single body has only a and g.
    """
    inertia = values["rotor_kg_m2"] * values["gear"] ** 2
    if kind == "motor":
        return inertia, 0.0, 0.0, 0.0, 0.0
    if kind == PENDULUM:
        return pendulum(values, inertia)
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


def pendulum(v, rotor):
    """Two uniform tubes with point masses at the hinge and the tip."""
    lower, upper, over = (
        v[k] / 1000 for k in ("lower_mm", "upper_mm", "lower_overhang_mm")
    )
    joint, tip = v["joint_g"] / 1000, v["tip_g"] / 1000

    def tube(side, end):
        mass = v[f"{side}_mass_g"] / 1000
        length = v[f"{side}_length_mm"] / 1000
        radius = v[f"{side}_od_mm"] / 2000
        return mass, end - length / 2, mass * (length**2 / 12 + radius**2 / 2)

    m, r, i = tube("lower", lower + over)
    n, s, j = tube("upper", upper)
    a = i + m * r * r + (joint + n + tip) * lower**2 + rotor
    b = lower * (n * s + tip * upper)
    d = j + n * s * s + tip * upper**2
    g = v["gravity"] * (m * r + (joint + n + tip) * lower)
    h = v["gravity"] * (n * s + tip * upper)
    return a, b, d, g, h


def dynamics(setup):
    """Terms of the shaft equation. Fitted ones replace the dimensions."""
    values = setup["values"]
    a, b, d, g, h = mechanics(setup["kind"], values)
    return {
        "inertia": a,
        "coupling": b,
        "upper_inertia": d,
        "gravity_nm": g,
        "upper_gravity": h,
        "hinge_damping_nm_s": values.get("hinge_damping_nm_s", 0.0),
        "drag_nm": values["drag_nm"],
        "low_speed_nm": 0.0,
        "transition_rad_s": values["transition_rad_s"],
        "viscous": 0.0,
        "bias_nm": values["bias_nm"],
        "nm_a": values["nm_a"],
    } | (setup.get("fitted") or {})


def load(terms, linked=True):
    """The physical load these terms describe, without its free link if asked."""
    links = [terms[key] for key in LINKS] if linked else []
    return Load(terms["inertia"], terms["gravity_nm"], *links)


def drag(terms):
    keys = "drag_nm", "low_speed_nm", "transition_rad_s", "viscous"
    return Drag(*(terms[key] for key in keys))


def dimensions(setup):
    """What makes two loads the same one, whatever was estimated since."""
    return {k: setup["values"][k] for k in keys(setup["kind"]) if k not in ESTIMATES}


def same_load(one, other):
    return one["kind"] == other["kind"] and dimensions(one) == dimensions(other)


def gain(setup):
    """Output acceleration per amp at rest. A free upper link hangs in line."""
    terms = dynamics(setup)
    return terms["nm_a"] / load(terms).resting_inertia


def model(setup, down):
    """The [model] fields of a RUN: what this load needs from the controller.

    `down` is the shaft count where it hangs, or None while that is unknown.
    Gravity then stays with the observer.
    """
    p = dynamics(setup)
    values = {
        "b0": gain(setup),
        "down": down or 0,
        "gravity": 0 if down is None else p["gravity_nm"] / p["nm_a"],
        "sliding": p["drag_nm"] / p["nm_a"],
        "low_speed": p["low_speed_nm"] / p["nm_a"],
        "transition": p["transition_rad_s"],
        "viscous": p["viscous"] / p["nm_a"],
        "offset": p["bias_nm"] / p["nm_a"],
    }
    maximum = firmware_limits.load()["protection"]["max_current_ma"] / 1000
    packet = {key: round(x * protocol.scale(key)) for key, x in values.items()}
    require(
        all(
            abs(values[k]) <= maximum
            for k in ("gravity", "sliding", "low_speed", "viscous", "offset")
        )
        and all(-(2**31) <= v < 2**31 for v in packet.values())
        and packet["b0"] > 0
        and packet["transition"] > 0,
        "Hardware model outside firmware range. Check the fitted terms.",
    )
    return packet


def check_numbers(values):
    for key, x in values.items():
        require(
            type(x) in (int, float) and math.isfinite(x),
            f"Enter a finite number for {key}.",
        )
        zero = key in MAY_BE_ZERO
        require(
            x > 0 or key == "bias_nm" or (zero and x == 0),
            f"Check {key}. Expected a {'nonnegative' if zero else 'positive'} value.",
        )


def check_pendulum(values):
    v = values
    require(
        v["lower_mm"] + v["lower_overhang_mm"] <= v["lower_length_mm"],
        "Base to hinge plus overhang exceeds lower tube length.",
    )
    require(
        v["upper_length_mm"] / 2 < v["upper_mm"] <= v["upper_length_mm"],
        "Hinge to tip must exceed half the upper tube length and fit the tube.",
    )
    a, b, d, g, h = mechanics(PENDULUM, v)
    require(
        all(map(math.isfinite, (a, b, d, g, h, a * d, b * b)))
        and a * d > b * b
        and min(g, h) > 0,
        "Check mass distribution and inertia for a hanging rig.",
    )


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
        check_numbers(values)
        if kind == PENDULUM:
            check_pendulum(values)
        elif kind == "rod":
            require(
                values["rod_offset_mm"] <= values["rod_length_mm"] / 2,
                "Mount the rod at or before its middle.",
            )
        speedup = gain({"kind": kind, "values": values})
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


def stored():
    """The saved configurations, or the first ones before anything is saved."""
    try:
        return json.loads(CONFIG.read_bytes())
    except FileNotFoundError:
        pass
    return {
        "installed": PENDULUM,
        "motor": {"values": STARTING_MOTOR, "measured": []},
        "configurations": {
            kind: {"name": HARDWARE[kind].label, "kind": kind}
            | {"values": STARTING[kind], "measured": []}
            for kind in (PENDULUM, "motor")
        },
    }


def compose(store, key):
    """One configuration with the shared motor constants, checked and versioned."""
    entry, motor = store["configurations"][key], store["motor"]
    kind = entry["kind"]
    require(kind in HARDWARE, "Unknown hardware kind.")
    load = split(entry["values"], entry["measured"], keys(kind))
    shared = split(motor["values"], motor["measured"], MOTOR_KEYS)
    values = load["values"] | shared["values"]
    measured = sorted(load["measured"] + shared["measured"])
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
    text = json.dumps(result, sort_keys=True)
    result |= {
        "version": hashlib.sha256(text.encode()).hexdigest(),
        "gain": gain(result),
        "fields": HARDWARE[kind].fields | MOTOR,
        "fitted_fields": FITTED["load"] | FITTED["motor"],
    }
    return result


def installed():
    store = stored()
    require(store["installed"] in store["configurations"], "No installed hardware.")
    result = compose(store, store["installed"])
    motor = {key: result["values"][key] for key in MOTOR_KEYS}
    return result | {
        "choices": [
            {"id": key, "name": entry["name"], "kind": entry["kind"]}
            for key, entry in store["configurations"].items()
        ],
        "kinds": {
            name: {"label": kind.label, "fields": kind.fields | MOTOR}
            | {"values": STARTING[name] | motor}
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


def learn(setup, terms):
    """Keep what a run taught about this load. The next run starts from it."""
    with WRITING:
        store = stored()
        key = store["installed"]
        require(
            compose(store, key)["version"] == setup["version"],
            "Hardware changed since the run.",
        )
        entry = store["configurations"][key]
        for part, holder in (("load", entry), ("motor", store["motor"])):
            learned = {k: terms[k] for k in FITTED[part] if k in terms}
            holder["fitted"] = holder.get("fitted", {}) | learned
        result = compose(store, key)
        model(result, 0)
        write(store)
        return snapshot(result)


def edit(data, current):
    """Install, save or delete. The caller holds the motor lock, USB closed."""
    require(
        isinstance(data, dict) and current["version"] == data.get("version"),
        "Hardware changed elsewhere. Reload before editing.",
    )
    with WRITING:
        store = stored()
        require(
            compose(store, store["installed"])["version"] == current["version"],
            "Hardware changed elsewhere. Reload before editing.",
        )
        change(data, store)


def change(data, store):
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


def write(store):
    CONFIG.parent.mkdir(exist_ok=True, parents=True)
    with tempfile.NamedTemporaryFile(
        mode="w", dir=CONFIG.parent, prefix=".settings-", delete=False
    ) as f:
        path = Path(f.name)
        try:
            json.dump(store, f, indent=2)
            f.flush()
            os.fsync(f.fileno())
            path.replace(CONFIG)
        finally:
            path.unlink(missing_ok=True)
