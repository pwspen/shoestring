"""Host side of the explicitly armed, zero-reference disturbance experiment."""

from robot.dashboard.motor_policy import integer, section
from robot.xdrive import require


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
    limits = [
        (10, 50),
        (10, 20000),
        (250, 5000),
        (1, 1000),
        (1, 200),
        (1, 50000),
        (2, 25),
        (10, 1000),
        (1, 100),
        (20, 500),
        (2 * p["pulse_ms"], 5000),
        (1, 20),
        (p["sweep_start_hz"], 30),
        (20, 500),
        (1, 2**31 - 1),
        (1, 1000),
        (1, 1000),
        (10, 1000),
    ]
    for n, (low, high) in zip(parameters(schema), limits, strict=True):
        require(
            low <= n <= high, "Observer or playground parameter exceeds firmware range"
        )
    require(
        50 <= p["peak_ma"] <= 200
        and p["sustained_ma"] <= min(p["peak_ma"], 100)
        and 100 <= p["speed_mrpm"] <= 3000
        and 100 <= p["travel_mdeg"] <= 10000
        and 100 <= p["duration_ms"] <= 30000
        and p["amplitude_ma"] <= p["max_ma"] <= min(50, p["sustained_ma"]),
        "Invalid playground limits",
    )
    s = section(
        schema,
        "observer_search",
        "eso_min_hz eso_max_hz walk_candidates quiet_ms quiet_counts warmup_ms step_ms",
        "walk_min_ma walk_max_ma step_ma detection_fraction",
        "fit_ms",
    )
    require(
        2 <= s["eso_min_hz"] <= 10 <= s["eso_max_hz"] <= 50
        and 2 <= s["walk_candidates"] <= 32
        and 0.001 <= s["walk_min_ma"] < s["walk_max_ma"] <= 100
        and s["warmup_ms"] < s["quiet_ms"] <= 1000
        and s["step_ms"] <= 500
        and s["step_ma"] <= 1000
        and s["detection_fraction"] <= 1
        and isinstance(s["fit_ms"], list)
        and 1 <= len(s["fit_ms"]) <= 100
        and all(
            type(h) is int and 1 <= h <= 100 and h + s["warmup_ms"] < 1000
            for h in s["fit_ms"]
        ),
        "Invalid observer search",
    )


def start(schema, values, selection):
    require(type(selection) is int and 0 <= selection < 5, "Choose one active observer")
    p = schema["playground"]
    require(
        values["mode"] in (1, 2)
        and values["goal"] == 0
        and values["ma"] <= p["peak_ma"]
        and values["sustain"] <= p["sustained_ma"]
        and values["mrpm"] <= p["speed_mrpm"]
        and values["travel"] <= p["travel_mdeg"]
        and 100 <= values["ms"] <= p["duration_ms"]
        and values["cp"] <= 1000
        and values["ci"] <= 2000
        and max(values["mv"], values["md"]) <= 1000,
        "Review the zero target and playground limits",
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
        and 0 <= kind <= 5
        and (num or kind == 0)
        and (kind or ma == 0)
        and abs(ma) <= min(schema["playground"]["max_ma"], limits["sustain"]),
        "Invalid disturbance",
    )
    return f"{num} {kind} {ma}"
