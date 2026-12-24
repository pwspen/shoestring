"""Compile the declared fields and modes with motor.toml values into one schema.

motor_fields.py declares every setting and mode. motor.toml holds only
values. The schema carries both to the page, which builds its form from it,
and to the server, which checks every request against it.
"""

import hashlib
import json
import math
import tomllib
from html import escape
from pathlib import Path

from robot import firmware_limits, protocol
from robot.control import balance_design
from robot.dashboard import (
    learning_settings,
    motor_experiment,
    motor_policy,
    rig_settings,
)
from robot.dashboard.motor_fields import (
    FIELDS,
    FORMULA_UNITS,
    GROUPS,
    LAYOUT,
    MODES,
    ORDINARY,
    describe,
)
from robot.dashboard.motor_fields import ceiling as field_ceiling
from robot.dashboard.motor_motion import STEP, TURN
from robot.dashboard.motor_policy import integer
from robot.firmware_limits import OUTPUT_COUNTS
from robot.xdrive import require

CONFIG_PATH = Path(__file__).resolve().parents[3] / "motor-control/motor.toml"
BALANCE_PATH = CONFIG_PATH.with_name("pendulum.toml")
SESSION_PATH = CONFIG_PATH.with_name("session.toml")
BIG = 2**31 - 1
# Fields the probe and pendulum modes take from their own settings.
DRIVE = ("peak", "sustained", "speed", "q_voltage", "d_voltage")


def source(raw=None):
    """motor.toml and session.toml as one table. Their sections never overlap."""
    motor = tomllib.loads((CONFIG_PATH.read_bytes() if raw is None else raw).decode())
    session = tomllib.loads(SESSION_PATH.read_text())
    overlap = motor.keys() & session.keys()
    require(not overlap, f"Sections in both motor.toml and session.toml: {overlap}")
    return motor | session


def scale(key):
    return protocol.scale(key)


def wire_range(key):
    """Integer wire range: the hardware ceiling, else positive. Zero means off
    or, for a blank field such as b0, unused."""
    field = FIELDS[key]
    high, path = field_ceiling(key)
    low = 0 if field.zero or field.blank else 1
    return (low, BIG if high is None else round(high * scale(key))), path


def bounds():
    """Integer wire ranges of every RUN field. The MCU enforces the same ceilings."""
    out = {key: wire_range(key)[0] for key in protocol.fields("run") if key in FIELDS}
    return out | {"mode": (0, len(ORDINARY) - 1), "goal": (-BIG, BIG)}


def compile_schema(source):
    motor_policy.validate(source)
    motor_experiment.validate(source)
    lim = firmware_limits.load()
    table = source["defaults"]
    values = {k: v for k, v in table.items() if not isinstance(v, dict)}
    overrides = {k: v for k, v in table.items() if isinstance(v, dict)}
    unknown = (values.keys() - FIELDS.keys()) | (overrides.keys() - MODES.keys())
    require(not unknown, f"Unknown motor.toml [defaults] keys {sorted(unknown)}")
    require(source["default_mode"] in MODES, "Unknown motor.toml default_mode")

    def initial(key, given):
        value = given.get(key)
        if value is None:
            return 0 if key == "duration" else None
        return integer(value, scale(key))

    fields = {name: describe(name) for name in FIELDS}
    fields["sweep_speed"]["min_abs"] = source["gravity"]["sweep"]["min_speed"]
    modes = {}
    defaults = {
        "mode": source["default_mode"],
        "shared": {"idle_current": None}
        | {key: initial(key, values) for group in GROUPS.values() for key in group},
        "modes": {},
    }
    for name, mode in MODES.items():
        local = list(mode.fields) + ([mode.target] if mode.target else [])
        unknown = overrides.get(name, {}).keys() - set(local)
        require(
            not unknown, f"Unknown motor.toml [defaults.{name}] keys {sorted(unknown)}"
        )
        defaults["modes"][name] = {
            key: initial(key, values | overrides.get(name, {})) for key in local
        }
        active = [key for group in mode.groups for key in GROUPS[group]]
        modes[name] = {
            "label": mode.label,
            "formula_units": FORMULA_UNITS.get(name),
            "wire": mode.wire,
            "groups": list(mode.groups),
            "fields": list(mode.fields),
            "target": mode.target or None,
            "live": list(mode.live),
            "check": mode.check,
            "hold": mode.hold,
            "active": active + local + list(mode.live),
        }
        if mode.target:
            fields[mode.target]["target"] = True
    source.update(fields=fields, modes=modes, groups=GROUPS, layout=LAYOUT)
    # Unused wire fields still need legal values.
    base = defaults["shared"] | defaults["modes"]["position"]
    base["b0"] = 0
    source["packet"] = {key: base.get(key, 0) for key in protocol.fields("run")}
    source["stream"] = protocol.fields("set")
    source["rated_current"] = lim["protection"]["max_current_ma"]
    source["firmware"] = lim
    tolerance = integer(source["motion"]["snaps"]["position_tolerance_deg"], 1000)
    source["snap_step"] = STEP / 1000
    source["snap_margin"] = (STEP + tolerance) / 1000
    probe = drive(source, source["probe"], "motor.toml [probe]")
    level = firmware_limits.probe_level()
    require(
        probe["peak"] >= level,
        f"motor.toml [probe] peak must cover the {level} mA level in "
        f"{firmware_limits.NAME} [probe]",
    )
    modes["probe"]["fixed"] = probe | {
        "duration": 0,
        # The firmware's own guard, in counts, shown as the field it replaces.
        "travel": math.ceil(lim["probe"]["travel_counts"] * TURN / OUTPUT_COUNTS),
    }
    raw = BALANCE_PATH.read_bytes()
    cfg = tomllib.loads(raw.decode())
    rig = source["rig"] = rig_settings.load(cfg)
    design = rig["default_design"] = balance_design.identity(raw)
    if not rig["matches"]:
        custom = balance_design.identity(raw, rig["values"])
        if rig["verified"] == custom:
            rig["matches"] = True
            design = custom
            cfg, _ = balance_design.assembly(raw, rig["values"])
    if rig["verified"] == "pending":
        rig["matches"] = False
    rig["controller"] = design
    a, m, sim = cfg["assembly"], cfg["motor"], cfg["simulation"]
    fixed = drive(
        source,
        {
            "peak": a["current_limit_a"] * 1000,
            "sustained": a["sustained_ma"],
            "speed": m["speed_limit_rpm"],
            "q_voltage": a["axis_mv"] / 1000,
            "d_voltage": a["axis_mv"] / 1000,
        },
        "pendulum.toml [assembly] and [motor]",
    )
    fixed |= {
        "duration": sim["duration_ms"],
        "travel": integer(sim["fall_deg"], scale("travel")),
    }
    for key in ("duration", "travel"):
        check(source, key, fixed[key], fixed)
    modes["balance"].update(
        fixed=fixed,
        design=design,
        assembly=a | {"joint_g": cfg["tube"]["joint_g"]},
    )
    host = learning_settings.host(source["learning"], cfg["learning"])
    sweep = learning_settings.load(host)
    modes["learn"].update(
        **sweep,
        fields_learn=learning_settings.fields(host),
        trace_samples=lim["trace"]["samples"],
        defaults_learn=host,
        assembly={
            key: modes["balance"]["assembly"][key]
            for key in ("lower_mm", "upper_mm", "lower_overhang_mm", "joint_g")
        },
        design=modes["balance"]["design"],
    )
    source["defaults"] = defaults
    validate_preferences(defaults, source)
    return source


def drive(schema, given, where):
    """Wire drive settings of a mode that brings its own, checked like any field."""
    require(given.keys() == set(DRIVE), f"Set {where} to {', '.join(DRIVE)}")
    values = {key: integer(given[key], scale(key)) for key in DRIVE}
    for key, value in values.items():
        check(schema, key, value, values)
    require(values["sustained"] <= values["peak"], f"{where}: sustained exceeds peak")
    return values


def revision(raw=None):
    files = (CONFIG_PATH.read_bytes() if raw is None else raw) + b"".join(
        path.read_bytes() for path in (SESSION_PATH, BALANCE_PATH)
    )
    return hashlib.sha256(files).hexdigest()


def load():
    # Snapshot before USB connect. Never read disk while streaming setpoints.
    try:
        raw = CONFIG_PATH.read_bytes()
        schema = compile_schema(source(raw))
        schema["revision"] = revision(raw)
        return schema
    except (KeyError, TypeError, AttributeError, ArithmeticError, ValueError) as exc:
        raise ValueError(
            f"Invalid settings in motor.toml or session.toml: {exc}"
        ) from exc


def describe_range(key, low, high, path, limit):
    field = FIELDS[key]
    s = scale(key)
    text = f"{low / s:g} to {high / s:g}" if high < BIG else f"at least {low / s:g}"
    if path:
        text += f", capped by {path} in {firmware_limits.NAME}"
    if limit:
        text += f", bounded by {limit}"
    return f"{text} {field.unit}".rstrip()


def check(schema, key, value, values, mode=None):
    """Require a wire value inside its range. Errors name the setting's key."""
    field = FIELDS[key]
    require(type(value) is int, f"{key} must be a whole number of wire units")
    if key == "duration" and value == 0:
        return
    (low, high), path = wire_range(key)
    # A saved or sent value is positive unless zero is a declared setting.
    low = low if field.zero else max(low, 1)
    if field.limit:
        limit = field.limit
        high = min(high, values[limit] - (limit == "travel"))
        low = integer(schema["fields"][key].get("min_abs", 0), scale(key))
        value = abs(value)
        path = ""
    where = f" for {MODES[mode].label}" if mode else ""
    require(
        low <= value <= high,
        f"{key} = {value / scale(key):g}{where} is outside "
        + describe_range(key, low, high, path, field.limit),
    )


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
        if key == "idle_current":
            require(
                value is None
                or (type(value) in (float, int) and 0 <= value < float("inf")),
                "Invalid idle_current",
            )
        elif key != "b0" or value is not None:
            validate(key, value, shared)
    require(shared["sustained"] <= shared["peak"], "sustained exceeds peak")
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
    for key, text in firmware_limits.display().items():
        html = html.replace("{{fw." + key + "}}", escape(text))
    html = html.replace("{{firmware_limits}}", firmware_limits.html())
    probe = schema["modes"]["probe"]["fixed"]
    html = html.replace(
        "{{probe_drive}}",
        f"{probe['peak']} mA peak, {probe['sustained']} mA sustained, "
        f"{probe['q_voltage'] / 1000:g} V per axis and {probe['speed'] / 1000:g} rpm",
    )
    return html.replace(
        "{{schema}}", json.dumps(schema, allow_nan=False).replace("<", "\\u003c")
    )
