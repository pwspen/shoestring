"""Validate host tuning before opening USB. Device deadlines remain independent."""

import math

from robot import firmware_limits
from robot.xdrive import require

TICKS_MS = firmware_limits.ticks_per_ms()  # RUST1 device clock
TICKS_S = 1000 * TICKS_MS


def integer(value, scale):
    require(type(value) in (float, int) and math.isfinite(value), "Expected a number")
    n = value * scale
    exact = abs(n - round(n)) < 1e-7  # unit: float tolerance
    require(exact, "Cannot represent limit in USB units")
    return round(n)


def section(source, path, integers, numbers="", choices=""):
    table = source
    for name in path.split("."):
        table = table[name]
    keys = set((integers + " " + numbers + " " + choices).split())
    require(table.keys() == keys, f"Check {path} settings {keys ^ table.keys()}")
    for key in integers.split():
        value = table[key]
        require(type(value) is int and 0 < value < 2**31, f"Invalid {path}.{key}")
    for key in numbers.split():
        value = table[key]
        require(
            type(value) in (int, float) and 0 < value < math.inf,
            f"Invalid {path}.{key}",
        )
    return table


def validate(source):
    for path, keys in (
        (
            "",
            "default_mode fields modes groups gravity motion telemetry history supervision display identification observers observer_search learning playground",
        ),
        ("gravity", "sweep fit"),
        ("motion", "snaps"),
        ("identification", "electrical mechanical rod shadow"),
    ):
        table = source[path] if path else source
        require(
            table.keys() == set(keys.split()),
            f"Check {path or 'motor'} sections {table.keys() ^ set(keys.split())}",
        )
    validate_telemetry(source)
    validate_motion(source)
    validate_display(source)
    validate_identification(source)


def validate_telemetry(source):
    t = section(
        source,
        "telemetry",
        "poll_hz buffer_ms serial_read_ms serial_write_ms first_report_ms",
        "gap_periods",
    )
    h = section(source, "history", "max_runs max_samples max_fit_runs")
    s = section(
        source,
        "supervision",
        "keep_ms echo_ms silence_ms feedback_age_ms hold_ms session_gap_ms session_silence_ms "
        "session_idle_ms browser_ack_ms browser_stream_ms browser_connect_ms request_ms",
    )
    period = 1000 / t["poll_hz"]
    session = firmware_limits.load()["session"]
    fresh = session["command_age_ticks"] / TICKS_MS
    hold = session["keep_timeout_ticks"] / TICKS_MS
    require(
        period >= 1 / TICKS_MS
        and max(period, s["keep_ms"]) <= s["echo_ms"] < s["feedback_age_ms"] < fresh
        and period < s["silence_ms"] <= s["feedback_age_ms"]
        and s["feedback_age_ms"] < s["hold_ms"] < hold,
        f"Check poll rate and supervision against the firmware's {fresh:g} ms "
        f"session.command_age_ticks and {hold:g} ms session.keep_timeout_ticks",
    )
    require(
        1 < t["gap_periods"] < 2
        and t["buffer_ms"] >= s["echo_ms"] + period
        and t["serial_read_ms"] < s["session_silence_ms"]
        and s["hold_ms"]
        <= s["session_gap_ms"]
        <= s["session_silence_ms"]
        < s["session_idle_ms"],
        "Inconsistent telemetry buffer or session timing",
    )
    t["gap_ticks"] = round(t["gap_periods"] * TICKS_S / t["poll_hz"])
    t["buffer_samples"] = math.ceil(t["buffer_ms"] / period)
    t["ticks_ms"] = TICKS_MS
    h["max_fit_runs"] = min(h["max_fit_runs"], h["max_runs"])


def validate_motion(source):
    t, s = source["telemetry"], source["supervision"]
    period = 1000 / t["poll_hz"]
    sweep = section(
        source,
        "gravity.sweep",
        "turns extra_turns timeout_ms ramp_tolerance_mrpm settle_ms pause_ms settle_timeout_ms",
        "overrun_deg",
    )
    fit = section(
        source,
        "gravity.fit",
        "minimum_turns min_samples max_gap_ms angle_bins",
        "max_speed_std_fraction max_speed_bias_fraction max_limited_fraction min_signal_ma min_r2 max_turn_deviation_deg max_observer_error_deg",
    )
    lim = firmware_limits.load()
    shortest, longest = lim["run"]["duration_ms"]
    # The firmware needs this long at rest before it accepts the next run.
    still = lim["session"]["stationary_ticks"] / TICKS_MS
    require(
        fit["minimum_turns"] <= sweep["turns"]
        and 0 < sweep["overrun_deg"] < 360
        and shortest <= sweep["timeout_ms"] <= longest
        and sweep["settle_ms"] < sweep["timeout_ms"]
        and still <= sweep["pause_ms"] < sweep["settle_timeout_ms"] < 2**31 / TICKS_MS
        and sweep["ramp_tolerance_mrpm"] < source["fields"]["sweep"]["min_abs"] * 1000,
        "Check gravity turn count, ramp and settling times against run.duration_ms "
        f"and session.stationary_ticks in {firmware_limits.NAME}",
    )
    require(
        4 <= fit["angle_bins"] <= 360000  # fixed: four bins to one per mdeg
        and period <= fit["max_gap_ms"] <= s["session_gap_ms"]
        and max(
            fit["min_r2"],
            fit["max_limited_fraction"],
            fit["max_speed_std_fraction"],
            fit["max_speed_bias_fraction"],
        )
        <= 1
        and max(fit["max_turn_deviation_deg"], fit["max_observer_error_deg"]) < 180,
        "Invalid gravity fit thresholds",
    )
    snaps = section(source, "motion.snaps", "", "position_tolerance_deg")
    rearm = lim["index"]["rearm_mdeg"] / 1000
    require(
        snaps["position_tolerance_deg"] < rearm,
        f"motion.snaps.position_tolerance_deg must be below the firmware's "
        f"index.rearm_mdeg = {rearm:g}° in {firmware_limits.NAME}",
    )


def validate_display(source):
    d = section(
        source,
        "display",
        "window_s save_delay_ms saved_notice_ms settings_request_ms",
        choices="floors windows_s averages_ms live_average_ms history_average_ms",
    )
    section(
        source,
        "display.floors",
        "",
        "angle velocity accel accelError q error headroom torque",
    )
    for key, minimum, defaults in (
        ("windows_s", 1, ["window_s"]),
        ("averages_ms", 0, ["live_average_ms", "history_average_ms"]),
    ):
        values = d[key]
        require(
            isinstance(values, list)
            and all(type(v) is int and minimum <= v < 2**31 / TICKS_MS for v in values)
            and sorted(set(values)) == values
            and all(type(d[k]) is int and d[k] in values for k in defaults),
            f"Invalid display.{key} or default",
        )
    d["buffer_s"] = max(d["windows_s"]) + max(d["averages_ms"]) / 1000


def validate_identification(source):
    e = section(
        source,
        "identification.electrical",
        "max_rotor_counts voltage_rail_mv discard_periods plateau_samples step_samples trial_hz",
        "level_error_ma min_step_ma min_resistance_ohm max_resistance_ohm min_inductance_uh max_inductance_uh max_flux_error min_harmonic_fraction min_low_frequency_gain trial_max_overshoot trial_max_flux_error",
    )
    probe = firmware_limits.load()["probe"]
    level = probe["level_samples"]
    periods = firmware_limits.load()["trace"]["samples"] // (
        level * len(probe["levels_ma"])
    )
    require(
        e["discard_periods"] < periods
        and e["plateau_samples"] <= level
        and 3 <= e["step_samples"] <= level  # fixed: three points for the step fit
        and e["min_resistance_ohm"] < e["max_resistance_ohm"]
        and e["min_inductance_uh"] < e["max_inductance_uh"]
        and e["min_harmonic_fraction"] < 1
        and e["trial_hz"] < TICKS_S / 2,
        "Invalid current probe analysis settings",
    )
    m = section(
        source,
        "identification.mechanical",
        "window_ms min_windows",
        "min_speed_rad_s min_bidirectional_rad_s min_accel_std_rad_s2 max_d_ma min_headroom_mv max_condition max_residual_fraction min_kt_nm_a max_kt_nm_a",
    )
    require(
        m["min_windows"] > 4  # fixed: more windows than fitted terms
        and m["min_kt_nm_a"] < m["max_kt_nm_a"]
        and m["max_residual_fraction"] < 1,
        "Invalid motion analysis settings",
    )

    rod = section(
        source,
        "identification.rod",
        "memory_s refresh_ms min_direction_ms",
        "min_arc_deg outlier_ma",
    )
    require(
        rod["min_arc_deg"] < 360
        and rod["memory_s"] * TICKS_S < 2**31
        and max(rod["refresh_ms"], m["window_ms"] + 2 * rod["min_direction_ms"])
        < rod["memory_s"] * 1000,
        "Invalid rod model coverage or timing",
    )
    shadow = section(
        source,
        "identification.shadow",
        "correlation_ms leg_ms",
        "variation max_span_deg",
    )
    require(
        shadow["correlation_ms"] < rod["memory_s"] * 1000
        and shadow["max_span_deg"] <= 360
        and shadow["leg_ms"] * (1 - shadow["variation"]) > m["window_ms"]
        and shadow["leg_ms"] * source["telemetry"]["poll_hz"]
        <= 1_000_000,  # fixed: shadow model sample budget
        "Invalid shadow model timing or travel",
    )
