"""Host side of the explicitly armed, zero-reference disturbance experiment."""

from robot import firmware_limits
from robot.dashboard.motor_policy import integer, section
from robot.xdrive import require

ESTIMATORS = 5  # unit: two fixed ESOs, the steady KF, the KF and the adaptive KF
KINDS = 5  # unit: pulse, step, sweep, random and doublet disturbances


def parameters(schema):
    o = schema["observers"]
    p = schema["playground"]
    # Integer units follow Setup::parse. Scaled values must round-trip.

    return [
        o["alternate_hz"],
        integer(o["walk_ma"], 1000),
        integer(o["encoder_sigma_counts"], 1000),
        integer(o["initial_speed_counts_ms"], 1000),
        o["initial_disturbance_ma"],
        integer(o["adapt_rate"], 1000000),
        o["nis_cap"],
        integer(o["min_scale"], 1000),
        o["max_scale"],
        p["pulse_ms"],
        p["pattern_ms"],
        p["sweep_start_hz"],
        p["sweep_end_hz"],
        p["random_step_ms"],
        p["seed"],
        p["settle_mdeg"],
        p["settle_mrpm"],
        p["settle_ms"],
    ]


def validate(schema):
    section(
        schema,
        "observers",
        "alternate_hz initial_disturbance_ma nis_cap max_scale",
        "walk_ma encoder_sigma_counts initial_speed_counts_ms adapt_rate min_scale",
    )
    p = section(
        schema,
        "playground",
        "peak_ma sustained_ma speed_mrpm travel_mdeg duration_ms amplitude_ma max_ma pulse_ms pattern_ms sweep_start_hz sweep_end_hz random_step_ms seed settle_mdeg settle_mrpm settle_ms",
    )
    # Positive values come from section(). Only what keeps the estimators
    # and the stimulus well defined, and the hardware current ceiling.
    o = schema["observers"]
    firmware_limits.ceiling(
        p["peak_ma"], "protection.max_current_ma", "motor.toml playground.peak_ma"
    )
    require(
        o["min_scale"] <= o["max_scale"] and p["pattern_ms"] >= 2 * p["pulse_ms"],
        "Check motor.toml: observers.min_scale ≤ max_scale and "
        "playground.pattern_ms ≥ twice pulse_ms.",
    )
    require(
        p["sustained_ma"] <= p["peak_ma"]
        and p["amplitude_ma"] <= p["max_ma"] <= p["sustained_ma"],
        "Check motor.toml playground: amplitude ≤ max ≤ sustained ≤ peak.",
    )
    s = section(
        schema,
        "observer_search",
        "eso_min_hz eso_max_hz walk_candidates quiet_ms quiet_counts warmup_ms step_ms",
        "walk_min_ma walk_max_ma step_ma detection_fraction",
        "fit_ms",
    )
    require(
        s["eso_min_hz"] <= s["eso_max_hz"] and s["walk_min_ma"] < s["walk_max_ma"],
        "Check motor.toml observer_search: each minimum below its maximum.",
    )
    require(
        2 <= s["walk_candidates"] <= 32  # fixed: offline search grid size
        and s["warmup_ms"] < s["quiet_ms"] <= 1000  # fixed: offline quiet window
        and s["step_ms"] <= 500  # fixed: offline step length
        and s["step_ma"] <= 1000  # fixed: offline step size
        and s["detection_fraction"] <= 1
        and isinstance(s["fit_ms"], list)
        and 1 <= len(s["fit_ms"]) <= 100  # fixed: offline horizon count
        and all(
            type(h) is int
            and 1 <= h <= 100  # fixed: offline fit horizon
            and h + s["warmup_ms"] < 1000  # fixed: offline quiet window
            for h in s["fit_ms"]
        ),
        "Invalid motor.toml observer_search",
    )


def start(schema, values, selection):
    require(
        type(selection) is int and 0 <= selection < ESTIMATORS,
        "Choose one active observer",
    )
    p = schema["playground"]
    require(
        values["mode"] in (1, 2)  # unit: velocity or position
        and values["goal"] == 0
        and values["ma"] <= p["peak_ma"]
        and values["sustain"] <= p["sustained_ma"]
        and values["mrpm"] <= p["speed_mrpm"]
        and values["travel"] <= p["travel_mdeg"]
        and 0 < values["ms"] <= p["duration_ms"],
        "Review the zero target and the motor.toml playground limits.",
    )
    return " ".join(map(str, [selection, *parameters(schema)]))


def push(schema, limits, payload):
    require(
        isinstance(payload, dict)
        and payload.keys() == {"id", "kind", "ma"}
        and all(type(v) is int for v in payload.values()),
        "Expected a complete playground input",
    )
    num, kind, ma = payload["id"], payload["kind"], payload["ma"]
    require(
        0 <= num < 2**31
        and 0 <= kind <= KINDS
        and (num or kind == 0)
        and (kind or ma == 0)
        and abs(ma) <= min(schema["playground"]["max_ma"], limits["sustain"]),
        "Invalid disturbance",
    )
    return f"{num} {kind} {ma}"
