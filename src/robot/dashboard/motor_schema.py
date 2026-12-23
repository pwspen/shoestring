"""Compile the bench limits in display units into the form and USB validation rules."""

import hashlib
import json
import tomllib
import zlib
from html import escape
from pathlib import Path

from robot.dashboard import learning_settings, motor_experiment, motor_policy
from robot.dashboard.motor_motion import STEP
from robot.dashboard.motor_policy import integer
from robot.rust_report import MAX_AXIS_MV
from robot.xdrive import require

CONFIG_PATH = Path(__file__).resolve().parents[3] / "motor-control/motor.toml"

BALANCE_PATH = CONFIG_PATH.with_name("pendulum.toml")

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


# Ordinary 17-field RUN commands. Gravity and oscillation use separate validation.
MODES = ("torque", "velocity", "position", "impedance", "probe")
EXTRA = {
    "cycle": (500, 300000),
    "alternate": (0, 300000),
    "period": (1, 3600000),  # Host timer. The panel range is in motor.toml.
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
    "cycle",
    "alternate",
    "period",
    "torque",
    "feed",
}


def usb_scale(key):
    if key in UNSCALED:
        return 1
    return 100 if key == "b0" else 1000


def compile_schema(source):
    motor_policy.validate(source)
    motor_experiment.validate(source)
    fields, modes, groups = source["fields"], source["modes"], source["groups"]
    wires = {name: i for i, name in enumerate(MODES)} | {
        "gravity": 1,
        "oscillate": 6,
        "balance": 7,
        "learn": 8,
    }
    require(modes.keys() == wires.keys(), "Invalid dashboard modes")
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
    defaults = {
        "mode": source["default_mode"],
        "shared": {"idle_ma": None},
        "modes": {},
    }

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
            type(mode["wire"]) is int and mode["wire"] == wires[name],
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
        ("learn", "cp", "maximum", 1),
        ("learn", "ci", "maximum", 2000),
        ("balance", "cp", "maximum", 1),
        ("balance", "ci", "maximum", 2000),
        ("position", "response", "minimum", 186),
        ("oscillate", "response", "minimum", 186),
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
    source["rated_ma"] = BOUNDS["ma"][1]
    tolerance = integer(source["motion"]["snaps"]["position_tolerance_deg"], 1000)
    source["snap_step"] = STEP / 1000
    source["snap_margin"] = (STEP + tolerance) / 1000
    modes["probe"]["fixed"] = {
        "ma": 200,
        "ms": 0,
        "sustain": 100,
        "mrpm": 3000,
        "mv": 1000,
        "md": 1000,
        "travel": 349,
    }
    raw = BALANCE_PATH.read_bytes()
    cfg = tomllib.loads(raw.decode())
    a, m, sim = cfg["assembly"], cfg["motor"], cfg["simulation"]
    fixed = {
        "ma": integer(a["current_limit_a"], 1000),
        "sustain": a["sustained_ma"],
        "ms": sim["duration_ms"],
        "mrpm": integer(m["speed_limit_rpm"], 1000),
        "mv": a["axis_mv"],
        "md": a["axis_mv"],
        "travel": integer(sim["fall_deg"], 1000),
    }
    for key, cap in {
        "ma": 1000,
        "sustain": 500,
        "ms": 3000,
        "mrpm": 60000,
        "mv": 3000,
        "md": 3000,
        "travel": 30000,
    }.items():
        require(
            fixed[key] <= cap and fixed[key] > 0,
            "Balance limits exceed firmware envelope",
        )
        check(source, key, fixed[key], fixed)
    require(fixed["sustain"] <= fixed["ma"], "Balance sustained current exceeds peak")
    modes["balance"].update(
        fixed=fixed,
        design=zlib.crc32(raw),
        assembly=a | {"joint_g": cfg["tube"]["joint_g"]},
    )
    defaults_learn = {
        "duration_ms": 4000,
        "sample_hz": 1000,
        "fade_ms": 250,
        "peak_ma": 200,
        "sustained_ma": 100,
        "axis_v": 1,
        "speed_rpm": 10,
        "travel_deg": 9,
        **cfg["learning"],
    }
    sweep = learning_settings.load(defaults_learn)
    modes["learn"].update(
        **sweep,
        fields_learn=learning_settings.FIELDS,
        rates=learning_settings.RATES,
        defaults_learn=defaults_learn,
        assembly={
            key: modes["balance"]["assembly"][key]
            for key in ("lower_mm", "upper_mm", "lower_overhang_mm", "joint_g")
        },
        design=modes["balance"]["design"],
    )
    source["defaults"] = defaults
    validate_preferences(defaults, source)
    return source


def revision(raw=None):
    return hashlib.sha256(
        (CONFIG_PATH.read_bytes() if raw is None else raw) + BALANCE_PATH.read_bytes()
    ).hexdigest()


def load():
    # Snapshot before USB connect. Never read disk while streaming setpoints.
    try:
        raw = CONFIG_PATH.read_bytes()
        schema = compile_schema(tomllib.loads(raw.decode()))
        schema["revision"] = revision(raw)
        return schema
    except (KeyError, TypeError, AttributeError, ArithmeticError, ValueError) as exc:
        raise ValueError(f"Invalid settings in {CONFIG_PATH.name}: {exc}") from exc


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


def render(html, *, history=False):
    schema = load()
    display = schema["display"]
    average = display["history_average_ms" if history else "live_average_ms"]

    def options(values, default, label):
        return "".join(
            f'<option value="{v}"{" selected" if v == default else ""}>{label(v)}</option>'
            for v in values
        )

    def duration(ms):
        return f"{ms / 1000:g} s" if ms % 1000 == 0 else f"{ms} ms"

    html = html.replace(
        "{{averages}}",
        options(
            display["averages_ms"],
            average,
            lambda ms: duration(ms) + " avg" if ms else "Raw",
        ),
    )
    prefix = "" if history else "Last "
    html = html.replace(
        "{{windows}}",
        options(
            display["windows_s"],
            display["window_s"],
            lambda seconds: f"{prefix}{seconds} s",
        ),
    )
    sweep = schema["gravity"]["sweep"]
    html = html.replace("{{sweep_timeout}}", duration(sweep["timeout_ms"])).replace(
        "{{sweep_cap}}", str(sweep["turns"] + sweep["extra_turns"])
    )
    html = html.replace(
        "{{snap_tolerance}}", str(schema["motion"]["snaps"]["position_tolerance_deg"])
    )
    for key, value in schema["supervision"].items():
        html = html.replace("{{" + key + "}}", duration(value))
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
        for row in (buttons[:3], buttons[3:6], buttons[6:])
    )
    return html.replace("{{buttons}}", rows).replace(
        "{{schema}}", json.dumps(schema, allow_nan=False).replace("<", "\\u003c")
    )
