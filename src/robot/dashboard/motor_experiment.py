"""Host side of the explicitly armed, zero-reference disturbance experiment."""

from robot import firmware_limits
from robot.dashboard.motor_policy import integer, section
from robot.xdrive import require

ESTIMATORS = 5  # unit: two fixed ESOs, the steady KF, the KF and the adaptive KF
# Each wire parameter in Setup::parse order with the limits.toml key bounding it.
SOURCES = [
    "lab.eso_hz",
    "lab.walk_micro_ma",
    "lab.encoder_sigma_milli_counts",
    "lab.initial_speed_milli_counts_ms",
    "lab.initial_disturbance_ma",
    "lab.adapt_rate_micro",
    "lab.nis_cap",
    "lab.min_scale_milli",
    "lab.max_scale",
    "lab.pulse_ms",
    "lab.pattern_ms_max",
    "lab.sweep_start_hz",
    "lab.sweep_end_hz_max",
    "lab.random_step_ms",
    None,  # seed, any nonzero
    "lab.settle_mdeg",
    "lab.settle_mrpm",
    "lab.settle_ms",
]
NAMES = [
    "observers.alternate_hz",
    "observers.walk_ma",
    "observers.encoder_sigma_counts",
    "observers.initial_speed_counts_ms",
    "observers.initial_disturbance_ma",
    "observers.adapt_rate",
    "observers.nis_cap",
    "observers.min_scale",
    "observers.max_scale",
    "playground.pulse_ms",
    "playground.pattern_ms",
    "playground.sweep_start_hz",
    "playground.sweep_end_hz",
    "playground.random_step_ms",
    "playground.seed",
    "playground.settle_mdeg",
    "playground.settle_mrpm",
    "playground.settle_ms",
]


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
    lim = firmware_limits.load()
    for n, path, name in zip(parameters(schema), SOURCES, NAMES, strict=True):
        if path is None:
            require(0 < n < 2**31, f"Invalid motor.toml {name}")
            continue
        bounds = firmware_limits.key(path)
        if not isinstance(bounds, list):
            # The lower end of these follows another parameter.
            low = (
                2 * p["pulse_ms"]
                if path == "lab.pattern_ms_max"
                else p["sweep_start_hz"]
            )
            bounds = [low, bounds]
        require(
            bounds[0] <= n <= bounds[1],
            f"motor.toml {name} is {n} in USB units, outside the firmware range "
            f"{path} = {bounds} in {firmware_limits.NAME}.",
        )
    run = lim["run"]
    for key, path, floor in (
        ("peak_ma", "lab.peak_ma", "run.peak_ma"),
        ("sustained_ma", "lab.sustained_ma", "run.sustained_ma"),
        ("speed_mrpm", "lab.speed_mrpm", "run.speed_mrpm"),
        ("travel_mdeg", "lab.travel_mdeg", "run.travel_mdeg"),
        ("duration_ms", "lab.duration_ms", "run.duration_ms"),
        ("max_ma", "lab.push_ma", None),
    ):
        firmware_limits.ceiling(p[key], path, f"motor.toml playground.{key}")
        if floor:
            require(
                p[key] >= firmware_limits.key(floor)[0],
                f"motor.toml playground.{key} is below the firmware's {floor}.",
            )
    firmware_limits.span(
        p["duration_ms"], "lab.duration_ms", "motor.toml playground.duration_ms"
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
    # The grid must include the bench's own observer and stay deployable.
    walk_low, walk_high = (x / 1000 for x in lim["lab"]["walk_micro_ma"])
    require(
        lim["ladrc"]["observer_hz"][0]
        <= s["eso_min_hz"]
        <= run["observer_hz"][1]
        <= s["eso_max_hz"]
        <= lim["lab"]["eso_hz"][1]
        and walk_low <= s["walk_min_ma"] < s["walk_max_ma"] <= walk_high,
        f"Check motor.toml observer_search against lab.eso_hz, ladrc.observer_hz "
        f"and lab.walk_micro_ma in {firmware_limits.NAME}.",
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
    lab = firmware_limits.load()["lab"]
    require(
        values["mode"] in (1, 2)  # unit: velocity or position
        and values["goal"] == 0
        and values["ma"] <= p["peak_ma"]
        and values["sustain"] <= p["sustained_ma"]
        and values["mrpm"] <= p["speed_mrpm"]
        and values["travel"] <= p["travel_mdeg"]
        and lab["duration_ms"][0] <= values["ms"] <= p["duration_ms"]
        and values["cp"] <= lab["current_p_milli"]
        and values["ci"] <= lab["current_i"]
        and max(values["mv"], values["md"]) <= lab["axis_mv"],
        "Review the zero target and playground limits. Current loop gains and "
        f"voltages must stay within lab.* in {firmware_limits.NAME}.",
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
        and 0 <= kind <= firmware_limits.load()["lab"]["push_kinds"]
        and (num or kind == 0)
        and (kind or ma == 0)
        and abs(ma) <= min(schema["playground"]["max_ma"], limits["sustain"]),
        "Invalid disturbance",
    )
    return f"{num} {kind} {ma}"
