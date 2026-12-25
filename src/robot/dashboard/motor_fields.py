"""Every motor setting and mode, declared once.

A field's name is its TOML key, its form id, its wire field in
firmware/rust/protocol.toml and the name in every error. Values are in the
display units given here. Wire integers are value × protocol.scale(name).
The only ceilings are the hardware ones in firmware/rust/limits.toml.
"""

from dataclasses import asdict, dataclass

from robot import firmware_limits, protocol


@dataclass(frozen=True)
class Field:
    label: str
    unit: str = ""
    step: float = 1
    zero: bool = False  # zero is allowed, usually meaning off
    ceiling: str = ""  # limits.toml [protection] key capping the value
    blank: str = ""  # placeholder when an empty field is allowed
    limit: str = ""  # a signed setpoint is bounded by this field's value
    slider: str = ""  # "percent" of the ceiling or "bus" voltage
    hint: str = ""


FIELDS = {
    # Drive limits.
    "peak": Field("Peak current", "mA", ceiling="max_current_ma", slider="percent"),
    "sustained": Field(
        "Sustained", "mA", ceiling="max_current_ma", hint="Thermal baseline"
    ),
    "q_voltage": Field("q voltage", "V", 0.001, ceiling="max_axis_mv", slider="bus"),
    "d_voltage": Field("d voltage", "V", 0.001, ceiling="max_axis_mv", slider="bus"),
    "duration": Field("Drive time", "ms", zero=True, blank="Off"),
    # Warnings only.
    "q_warning": Field("q error", "mA"),
    "d_warning": Field("d current", "mA"),
    # Gains.
    "current_p": Field("Current P", step=0.01),
    "current_i": Field("Current I", zero=True),
    "observer": Field("Observer", "Hz"),
    "response": Field("Response", "ms"),
    # Supplied by the installed hardware, never entered.
    "b0": Field("Accel. per amp", "rad/s²/A", 0.01, blank="Hardware"),
    # Motion.
    "speed": Field("Speed limit", "rpm", 0.01),
    "ramp": Field("Ramp", "rpm/s", 0.001),
    "travel": Field("Travel stop", "°", 0.01),
    # Impedance setpoints, streamed by the server while held.
    "angle": Field("Rest angle", "°", 0.01, limit="travel"),
    "bias": Field("Bias", "mA", limit="peak"),
    "velocity": Field("Speed ref", "rpm", 0.01, limit="speed"),
    "stiffness": Field("Stiffness", "A/rad", 0.001, zero=True),
    "damping": Field("Damping", "A·s/rad", 0.001, zero=True),
    # Learn links, saved in learning.toml with peak, sustained, speed,
    # travel, duration and damping above.
    "sample_rate": Field("Recording", "Hz"),
    "start_frequency": Field("Start", "Hz", 0.001),
    "end_frequency": Field("End", "Hz", 0.001),
    "fade": Field("Fade each end", "ms"),
    "amplitude": Field("Excitation", "A", 0.001, zero=True),
    "centering": Field("Centering", "A/rad", 0.001, zero=True),
    "upper_stop": Field("Upper link stop", "°", 0.001),
    "axis_voltage": Field("Each axis", "V", 0.001, ceiling="max_axis_mv"),
    "min_span": Field("Warn below peak-to-peak motion", "°", 0.01),
    "holdout": Field("Final test interval", "ms"),
    # Power meter, saved with the shared settings.
    "idle_current": Field(
        "Measured idle draw", "mA", 0.001, zero=True, blank="Optional"
    ),
}

# Settings that modes share through config.json "shared".
GROUPS = {
    "motor": ("current_p", "current_i", "q_warning", "d_warning"),
    "drive": ("peak", "sustained", "q_voltage", "d_voltage"),
    "ladrc": ("response", "observer"),
    "ramp": ("ramp",),
}


@dataclass(frozen=True)
class Mode:
    label: str
    wire: int  # protocol.toml [run] mode
    groups: tuple = ("motor",)
    fields: tuple = ()
    # What the formula may command: gearbox output units or quadrature current.
    units: tuple = ()
    check: str = "Check"  # gate-off check button
    hold: str = "Hold to run"


# The first four play a formula. Probe is a fixed waveform and the last two
# need the double pendulum and its firmware design.
MODES = {
    "torque": Mode("Torque", 0, ("motor", "drive"), ("speed",), ("A", "N·m")),
    "velocity": Mode(
        "Velocity", 1, ("motor", "drive", "ladrc", "ramp"), ("speed",), ("rpm",)
    ),
    "position": Mode(
        "Position", 2, ("motor", "drive", "ladrc"), ("speed", "travel"), ("°",)
    ),
    "impedance": Mode(
        "Impedance",
        3,
        ("motor", "drive"),
        ("speed", "travel", "stiffness", "damping"),
        ("°", "A", "N·m"),
    ),
    "probe": Mode("Current test", 4, hold="Hold to test"),
    "learn": Mode(
        "Identify links", 8, units=("A", "N·m"), check="Rehearse", hold="Hold to learn"
    ),
    "balance": Mode("Balance", 7, check="Rehearse", hold="Hold to balance"),
}
# Ordinary RUN modes by wire number. The pendulum modes add their own fields.
ORDINARY = ("torque", "velocity", "position", "impedance", "probe")
FORMULA = tuple(name for name, mode in MODES.items() if mode.units)
# Modes whose formula and settings are saved with the shared settings.
SAVED = tuple(name for name in FORMULA if MODES[name].fields)

# Form layout: which fields each section of the page shows, in order.
LAYOUT = {
    "gains": ("current_p", "current_i"),
    "warnings": ("q_warning", "d_warning"),
    "limits": GROUPS["drive"],
    "ladrc": GROUPS["ladrc"],
    "ramp": GROUPS["ramp"],
    "motion": ("speed", "travel"),
    "spring": ("stiffness", "damping"),
    "learn-sweep": (
        "duration",
        "sample_rate",
        "start_frequency",
        "end_frequency",
        "fade",
        "amplitude",
        "centering",
        "damping",
    ),
    "learn-limits": (
        "peak",
        "sustained",
        "speed",
        "travel",
        "upper_stop",
        "axis_voltage",
    ),
    "learn-fit": ("min_span", "holdout"),
}
LEARN = tuple(
    name
    for section in ("learn-sweep", "learn-limits", "learn-fit")
    for name in LAYOUT[section]
)

# Names before this file existed, for saved settings and recorded runs.
RENAMED = {
    "ma": "peak",
    "sustain": "sustained",
    "mv": "q_voltage",
    "md": "d_voltage",
    "qe": "q_warning",
    "de": "d_warning",
    "cp": "current_p",
    "ci": "current_i",
    "ms": "duration",
    "mrpm": "speed",
    "accel": "ramp",
    "cycle": "period",
    "alternate": "second_period",
    "up-speed": "snap_speed",
    "rpm": "target_speed",
    "sweep": "sweep_speed",
    "feed": "bias",
    "idle_ma": "idle_current",
    # learning.toml
    "duration_ms": "duration",
    "sample_hz": "sample_rate",
    "start_hz": "start_frequency",
    "end_hz": "end_frequency",
    "fade_ms": "fade",
    "amplitude_a": "amplitude",
    "centering_a_rad": "centering",
    "damping_a_rad_s": "damping",
    "peak_ma": "peak",
    "sustained_ma": "sustained",
    "speed_rpm": "speed",
    "travel_deg": "travel",
    "upper_stop_deg": "upper_stop",
    "axis_v": "axis_voltage",
    "min_span_deg": "min_span",
    "holdout_ms": "holdout",
}
# The old gravity snap "period" became snap_period. Only in that mode.
RENAMED_GRAVITY = {"period": "snap_period"}


def renamed(values, mode=None):
    """Copy of a settings dict with any old names replaced. New names win."""
    table = RENAMED | (RENAMED_GRAVITY if mode == "gravity" else {})
    out = {}
    for key, value in values.items():
        new = table.get(key, key)
        if new not in out or key == new:
            out[new] = value
    return out


def scale(name):
    return protocol.scale(name)


def ceiling(name):
    """Largest allowed display value, or None, and the limits.toml key."""
    field = FIELDS[name]
    if not field.ceiling:
        return None, ""
    path = f"protection.{field.ceiling}"
    return firmware_limits.key(path) / scale(name), path


def lowest(name):
    """Smallest allowed display value: zero where it means off, else one step."""
    field = FIELDS[name]
    return 0 if field.zero else field.step


def describe(name):
    """The field as the page uses it, with its derived range and scale. A
    signed target has no fixed range: its limit field's value bounds it."""
    field = FIELDS[name]
    high, path = ceiling(name)
    return asdict(field) | {
        "name": name,
        "scale": scale(name),
        "min": None if field.limit else lowest(name),
        "max": high,
        "ceiling": path,
    }


# Assembly inputs are engineering units, never RUN packet fields.
# Constants of the GIM8108-8 and its drive, shared by every configuration.
MOTOR = {
    "Motor": {
        "nm_a": ("Output torque", "N·m/A"),
        "rotor_kg_m2": ("Rotor inertia", "kg·m²"),
        "gear": ("Gear ratio", "×"),
        "rotor_counts": ("Rotor encoder", "counts/rev"),
        "lag_ms": ("Current lag", "ms"),
        "ripple_ma": ("Current ripple", "mA"),
        "drag_nm": ("Motor drag", "N·m"),
        "transition_rad_s": ("Drag transition", "rad/s"),
        "bias_nm": ("Torque bias", "N·m"),
    }
}

# Optional results of the fit workspace. The load terms replace what the
# dimensions predict. The motor terms are zero until fitted, except a bias
# entered by hand. The pendulum firmware is built without these.
FITTED = {
    "load": {
        "inertia": ("Fitted inertia", "kg·m²"),
        "gravity_nm": ("Fitted gravity torque", "N·m"),
    },
    "motor": {
        "viscous": ("Viscous drag", "N·m·s/rad"),
        "low_speed_nm": ("Extra low-speed drag", "N·m"),
        "bias_nm": ("Fitted bias", "N·m"),
    },
}


@dataclass(frozen=True)
class Hardware:
    label: str
    fields: dict


# What can be on the output shaft. Another kind needs its fields here and its
# mechanics in hardware.py.
HARDWARE = {
    "motor": Hardware("Bare motor", {}),
    "rod": Hardware(
        "Rod",
        {
            "Rod": {
                "rod_length_mm": ("Length", "mm"),
                "rod_mass_g": ("Mass", "g"),
                "rod_offset_mm": ("End to shaft", "mm"),
                "tip_g": ("Tip weight", "g"),
                "gravity": ("Gravity", "m/s²"),
            }
        },
    ),
    "pendulum": Hardware(
        "Double pendulum",
        {
            "Links": {
                "lower_mm": ("Base to hinge", "mm"),
                "upper_mm": ("Hinge to tip", "mm"),
                "joint_g": ("Hinge mass", "g"),
                "tip_g": ("Tip ballast", "g"),
                "lower_overhang_mm": ("Past lower hinge", "mm"),
                "hinge_damping_nm_s": ("Hinge damping", "N·m·s/rad"),
                "gravity": ("Gravity", "m/s²"),
            },
            "Tubes": {
                f"{side}_{key}": (f"{side.title()} {label}", unit)
                for key, label, unit in (
                    ("length_mm", "length", "mm"),
                    ("mass_g", "mass", "g"),
                    ("od_mm", "outside diameter", "mm"),
                )
                for side in ("lower", "upper")
            },
        },
    ),
}
