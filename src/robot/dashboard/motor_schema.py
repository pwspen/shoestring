"""Compile the bench limits in display units into the form and USB validation rules."""

import json
import math
import tomllib
from html import escape
from pathlib import Path

from robot.dashboard.motor_motion import MIN_TRAVEL
from robot.rust_report import MAX_AXIS_MV
from robot.xdrive import require

LIMITS = Path(__file__).resolve().parents[3] / "motor-control/limits.toml"

# Wire units are integers. The MCU enforces these bounds independently.
BOUNDS = {
    "mode": (0, 4),
    "goal": (-359999, 359999),
    "ma": (50, 7000),
    "mrpm": (100, 60000),
    "mv": (100, MAX_AXIS_MV),
    "ms": (0, 3600000),
    "cp": (10, 100000),
    "ci": (0, 10000),
    "md": (100, MAX_AXIS_MV),
    "qe": (1, 250),
    "de": (1, 250),
    "travel": (100, 360000),
    "accel": (100, 60000),
    "response": (100, 2000),
    "observer": (10, 10),
    "b0": (0, 100000),
    "sustain": (1, 7000),
}


# Only these names have hardware commands. Gravity is a procedure over two commands.
MODES = ("torque", "velocity", "position", "impedance", "probe")
EXTRA = {
    "dwell": (1, 3600000),  # Host timer. The panel range is in limits.toml.
    "up-speed": BOUNDS["mrpm"],
    "stiffness": (0, 20000),
    "damping": (0, 2000),
}
LIVE = ("angle", "velocity", "stiffness", "damping", "feed")
# These conversions belong to the Rust protocol. TOML values use panel units.
UNSCALED = {
    "ma",
    "sustain",
    "qe",
    "de",
    "ci",
    "observer",
    "response",
    "ms",
    "dwell",
    "torque",
    "feed",
}


def usb_scale(key):
    if key in UNSCALED:
        return 1
    return 100 if key == "b0" else 1000


def integer(value, scale):
    require(type(value) in (float, int) and math.isfinite(value), "Expected a number")
    n = value * scale
    require(abs(n - round(n)) < 1e-7, "Cannot represent limit in USB units")
    return round(n)


def compile_schema(source):
    fields, modes, groups = source["fields"], source["modes"], source["groups"]
    require(set(modes) == {*MODES, "gravity"}, "Invalid dashboard modes")
    for key, field in fields.items():
        scale = field["scale"] = usb_scale(key)
        require(isinstance(field["label"], str), f"Invalid label for {key}")
        step = integer(field.setdefault("step", 1 / scale), scale)
        require(step > 0, f"Invalid step for {key}")
        if "limit" in field:
            bound = field["limit"]
            require(
                bound in ("ma", "mrpm", "travel") and usb_scale(bound) == scale,
                "Invalid target reference",
            )
            field.setdefault("max", fields[bound]["max"])
            require(integer(field["max"], scale) > 0, f"Invalid maximum for {key}")
            field["min"] = -field["max"]
            require(
                0 <= field.get("min_abs", 0) <= field["max"], "Invalid target range"
            )
            integer(field.get("min_abs", 0), scale)
            continue
        low, high = BOUNDS[key] if key in BOUNDS else EXTRA[key]
        if key == "ms":
            low = 100
        if key == "b0":
            low = 10
        if key == "response":
            low = 125
        require(
            low <= integer(field["min"], scale) <= integer(field["max"], scale) <= high,
            f"{key} bounds exceed the firmware range",
        )
    require(
        set(modes["impedance"]["live"]) == {"angle", "feed", "velocity"},
        "Invalid live targets",
    )
    shared = [key for group in groups.values() for key in group]
    defaults = {"mode": "velocity", "shared": {"idle_ma": None}, "modes": {}}

    def initial(key, overrides):
        field = fields[key]
        value = overrides.get(key, field.get("default"))
        if value is None:
            return 0 if key == "ms" else None
        return integer(value, field["scale"])

    for key in shared:
        defaults["shared"][key] = initial(key, {})
    for name, mode in modes.items():
        require(
            type(mode["wire"]) is int
            and mode["wire"] == MODES.index("velocity" if name == "gravity" else name),
            "Invalid mode number",
        )
        require(isinstance(mode["label"], str), f"Invalid {name} label")
        active = [k for group in mode["groups"] for k in groups[group]]
        local = mode["fields"].copy()
        if "target" in mode:
            local.append(mode["target"])
            fields[mode["target"]]["target"] = True
        mode["active"] = active + local + mode.get("live", [])
        require(
            len(set(mode["active"])) == len(mode["active"])
            and set(mode["active"]) <= fields.keys(),
            "Invalid field list",
        )
        defaults["modes"][name] = {
            key: initial(key, mode.get("defaults", {})) for key in local
        }
        require(
            mode.get("defaults", {}).keys() <= set(local), f"Unknown {name} default"
        )
        for group in ("minimum", "maximum"):
            for key, value in mode.get(group, {}).items():
                field = fields[key]
                require(
                    key in mode["active"] and field["min"] <= value <= field["max"],
                    f"Invalid {name} {key} override",
                )
                integer(value, field["scale"])
    for name, key, edge, limit in (
        ("probe", "cp", "maximum", 1),
        ("probe", "ci", "maximum", 2000),
        ("position", "response", "minimum", 186),
        ("gravity", "response", "minimum", 186),
    ):
        mode = modes[name]
        bounds = mode.setdefault(edge, {})
        value = bounds.setdefault(key, limit)
        if edge == "maximum":
            require(value <= limit, f"{name} {key} exceeds firmware range")
        else:
            require(value >= limit, f"{name} {key} below firmware minimum")
    # Unused wire fields still need legal values. The powered test has fixed
    # hardware ceilings independent of the operator's ordinary drive limits.
    base = defaults["shared"] | defaults["modes"]["position"]
    base.update(b0=0, accel=defaults["modes"]["velocity"]["accel"])
    source["packet"] = {key: base.get(key, 0) for key in BOUNDS}
    source["stream"] = LIVE
    source["snap_margin"] = MIN_TRAVEL / 1000
    modes["probe"]["fixed"] = {
        "ma": 200,
        "ms": 0,
        "sustain": 100,
        "mrpm": 3000,
        "mv": 1000,
        "md": 1000,
        "travel": 349,
    }
    source["defaults"] = defaults
    validate_preferences(defaults, source)
    return source


def load():
    # Snapshot once per new run. Never read disk while streaming setpoints.
    try:
        return compile_schema(tomllib.loads(LIMITS.read_text()))
    except (KeyError, TypeError, AttributeError, ArithmeticError, ValueError) as exc:
        raise ValueError(f"Invalid motor limits in {LIMITS.name}: {exc}") from exc


def check(schema, key, value, values, mode=None):
    field = schema["fields"][key]
    scale = field["scale"]
    spec = schema["modes"][mode] if mode else {}
    minimum = spec.get("minimum", {}).get(key, field["min"])
    maximum = spec.get("maximum", {}).get(key, field["max"])
    low, high = integer(minimum, scale), integer(maximum, scale)
    require(type(value) is int, f"Invalid {key}")
    if key == "ms" and value == 0:
        return
    if "limit" in field:
        limit = field["limit"]
        high = min(high, values[limit] - (limit == "travel"))
        low = integer(field.get("min_abs", 0), scale)
        value = abs(value)
    label = field["label"]
    if mode:
        label = f"{spec['label']} · {label}"
    require(low <= value <= high, f"Outside configured range for {label}")


def validate_preferences(data, schema, review=None):
    """On load retain old numeric values for correction after a limits edit."""

    def validate(key, value, values, mode=None):
        require(type(value) is int, f"Invalid {key}")
        try:
            check(schema, key, value, values, mode)
        except ValueError as exc:
            if review is None:
                raise
            review.append(str(exc))

    template = schema["defaults"]
    require(
        isinstance(data, dict) and data.keys() == template.keys(), "Invalid settings"
    )
    shared, profiles, selected = data["shared"], data["modes"], data["mode"]
    require(
        isinstance(shared, dict) and shared.keys() == template["shared"].keys(),
        "Invalid shared fields",
    )
    require(
        isinstance(profiles, dict)
        and profiles.keys() == template["modes"].keys()
        and isinstance(selected, str)
        and selected in profiles,
        "Invalid profiles",
    )
    for key, value in shared.items():
        if key == "idle_ma":
            require(
                value is None
                or (type(value) in (float, int) and 0 <= value < float("inf")),
                "Invalid idle current",
            )
        elif key != "b0" or value is not None:
            validate(key, value, shared)
    require(shared["sustain"] <= shared["ma"], "Sustained current exceeds peak")
    for name, profile in profiles.items():
        require(
            isinstance(profile, dict)
            and profile.keys() == template["modes"][name].keys()
            and all(type(value) is int for value in profile.values()),
            f"Invalid {name} fields",
        )
        for key, value in profile.items():
            validate(key, value, shared | profile, name)
    return data


def check_run(schema, values, name):
    mode = schema["modes"][name]
    require(values["mode"] == mode["wire"], "Invalid command mode")
    for key in mode["active"]:
        if key == mode.get("target"):
            check(schema, key, values["goal"], values, name)
        elif key in values:
            check(schema, key, values[key], values, name)


def render(html):
    schema = load()
    for key, field in schema["fields"].items():
        html = html.replace("{{" + key + "}}", escape(field["label"]))
        bounds = " ".join(f'{attr}="{field[attr]}"' for attr in ("min", "max", "step"))
        html = html.replace("{{" + key + "-bounds}}", bounds)
    buttons = []
    for name, mode in schema["modes"].items():
        anchor = ' id="sweep"' if name == "gravity" else ""
        buttons.append(
            f'<button{anchor} data-mode="{escape(name)}" aria-pressed="false">{escape(mode["label"])}</button>'
        )
    rows = "".join(
        '<div class="modes">' + "".join(row) + "</div>"
        for row in (buttons[:3], buttons[3:5], buttons[5:])
    )
    return html.replace("{{buttons}}", rows).replace(
        "{{schema}}", json.dumps(schema, allow_nan=False).replace("<", "\\u003c")
    )
