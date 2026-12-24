"""Offline estimates from the paired drive. No control or settings writes."""

import numpy as np

from robot import firmware_limits
from robot.dashboard import gravity, motor_schema
from robot.dashboard.motor_policy import TICKS_S
from robot.xdrive import require

DT = 1 / TICKS_S
PROBE = 4  # unit: mode number
LEARN = 8  # unit: mode number


def waveform():
    """Probe levels in mA, carriers per level and repeated periods."""
    lim = firmware_limits.load()
    probe = lim["probe"]
    levels = np.array(probe["levels_ma"])
    step = probe["level_samples"]
    return levels, step, lim["trace"]["samples"] // (step * len(levels))


def unpack(words):
    levels, step, periods = waveform()
    require(len(words) == periods * step * len(levels), "Incomplete current test")
    packed = np.asarray(words, dtype=np.int64)
    return (
        np.tile(np.repeat(levels, step), periods),
        ((packed & 4095) ^ 2048) - 2048,
        (((packed >> 12) & 4095) ^ 2048) - 2048,
        ((packed >> 24) ^ 128) - 128,
    )


def electrical(words, schema=None):
    """Estimate effective q-axis R and L from equal-polarity step pairs."""
    schema = schema or motor_schema.load()
    limits = schema["identification"]["electrical"]
    discard = limits["discard_periods"]
    level_ma, step, periods = waveform()
    target, q, v, position = unpack(words)
    require(
        np.ptp(position) <= limits["max_rotor_counts"],
        "Rotor moved. Back EMF would bias this fit.",
    )
    require(
        np.max(abs(v)) < limits["voltage_rail_mv"],
        "Voltage rail reached. Discard this test.",
    )

    # Average periods after startup, then fold both polarities together.
    def fold(a):
        # Each period is a positive then a negative half of two levels.
        halves = a.reshape(periods, 2, len(level_ma) // 2 * step)[discard:]
        return np.mean((halves[:, 0] - halves[:, 1]) / 2, axis=0)

    amps = fold(q) / 1000
    volts = fold(v) / 1000

    def levels(a):
        return a.reshape(2, step)[:, -limits["plateau_samples"] :].mean(axis=1)

    i0, i1 = levels(amps)
    require(
        np.max(abs(np.array([i0, i1]) * 1000 - level_ma[:2])) < limits["level_error_ma"]
        and (i1 - i0) * 1000 > limits["min_step_ma"],
        "Current did not settle at both test levels.",
    )
    v0, v1 = levels(volts)
    resistance = (v1 - v0) / (i1 - i0)
    require(
        limits["min_resistance_ohm"] < resistance < limits["max_resistance_ohm"],
        "Unreliable voltage difference between levels.",
    )
    # Integrate the voltage increment after the 80 -> 180 mA step.
    # The next timer preload takes effect at the following apex. Approximate
    # the centered pulse by its mean, delayed 1 + 600/8400 sample periods.
    step_window = slice(step, step + limits["step_samples"])
    delta = amps[step_window] - i0
    u = volts[step_window] - v0
    delayed = np.interp(
        np.arange(len(u)) - 1 - 600 / 8400, np.arange(-1, len(u)), np.r_[0.0, u], left=0
    )
    flux = np.cumsum(delayed[:-1] - resistance * (delta[1:] + delta[:-1]) / 2) * DT
    delta = delta[1:]
    # A sub-millivolt plateau error otherwise integrates into a large L bias.
    t = np.arange(1, len(delta) + 1) * DT
    inductance, drift = np.linalg.lstsq(np.column_stack((delta, t)), flux, rcond=None)[
        0
    ]
    flux -= drift * t
    error = np.linalg.norm(flux - inductance * delta) / max(1e-10, np.linalg.norm(flux))
    require(
        limits["min_inductance_uh"] < inductance * 1e6 < limits["max_inductance_uh"]
        and error < limits["max_flux_error"],
        "Inductance fit is inconsistent. Check noise and settling.",
    )
    response = (amps[step:] - i0) / (i1 - i0)
    rise = (
        np.argmax(response >= 0.9)  # unit: 10 to 90 % rise time
        - np.argmax(response >= 0.1)  # unit: 10 to 90 % rise time
    ) * DT
    overshoot = max(0.0, float(max(response) - 1))

    # Actual command-to-raw-current transfer on excited harmonics only.
    def spectrum(a):
        return np.fft.rfft(a.reshape(periods, -1)[discard:].mean(axis=0))

    ref = spectrum(target)
    bins = np.flatnonzero(abs(ref) > np.max(abs(ref)) * limits["min_harmonic_fraction"])
    ratio = abs(spectrum(q)[bins] / ref[bins])
    crossing = np.flatnonzero(
        (ratio[:-1] >= 1 / np.sqrt(2)) & (ratio[1:] < 1 / np.sqrt(2))
    )
    result = {
        "R effective · Ω": resistance,
        "Lq effective · µH": inductance * 1e6,
        "Flux fit error · %": 100 * error,
        "Iq rise 10–90% · ms": rise * 1000,
        "Overshoot · %": overshoot * 100,
    }
    if len(crossing) and ratio[0] > limits["min_low_frequency_gain"]:
        j = crossing[0]
        result["Iq −3 dB bracket · Hz"] = (
            f"{bins[j] / (512 * DT):.0f}–{bins[j + 1] / (512 * DT):.0f}"
        )
    else:
        result["Iq −3 dB bracket · Hz"] = "Unresolved"
    # PI zero cancels R/L in the ideal plant. Keep crossover low relative
    # to the sampling delay and 100 us feedback filter. Never auto-apply.
    hz = limits["trial_hz"]
    omega = 2 * np.pi * hz
    if (
        overshoot < limits["trial_max_overshoot"]
        and error < limits["trial_max_flux_error"]
    ):
        p, i = round(inductance * omega, 2), round(resistance * omega)
        # Suggest gains only if both are usable in the configured probe mode.
        try:
            motor_schema.check(schema, "cp", round(p * 1000), {}, "probe")
            motor_schema.check(schema, "ci", i, {}, "probe")
        except ValueError:
            pass
        else:
            result[f"Trial P · {hz} Hz"] = p
            result[f"Trial I · {hz} Hz"] = i
    return result


def regression(columns, y, limits):
    x = np.column_stack(columns + [np.ones_like(y)])
    scale = np.linalg.norm(x, axis=0)
    require(
        np.all(scale > 0) and np.linalg.cond(x / scale) < limits["max_condition"],
        "Need independent changes of speed and current.",
    )
    fit = np.linalg.lstsq(x / scale, y, rcond=None)[0] / scale
    residual = y - x @ fit
    require(
        np.std(y) > 1e-5  # unit: numerical floor
        and np.std(residual) < limits["max_residual_fraction"] * np.std(y),
        "Poor fit. Use smooth unloaded runs in both directions.",
    )
    return fit, float(np.std(residual))


def mechanical(runs, schema=None):
    """Use unwrapped short windows, excluding reversals, trips and saturation."""
    schema = schema or motor_schema.load()
    limits = schema["identification"]["mechanical"]
    electrical_limits = schema["identification"]["electrical"]
    blocks = []
    for run in runs:
        require(
            run["outcome"] == "Idle" and run["settings"]["mode"] != PROBE,
            "Select only completed motion runs.",
        )
        rows = [
            (s["tick"], s["speed"], s["q"], s["vq_mv"], s["d"], s["headroom_mv"])
            for s in run["samples"]
            if s["state"] == "drive"
        ]
        # Keep the window duration fixed when combining different report rates.
        hz = run["poll_hz"]
        gap = run["gap_ticks"] / TICKS_S
        span = max(1, round(hz * limits["window_ms"] / 1000))
        for start in range(0, len(rows) - span, span):
            tick, rpm, q, v, d, margin = np.asarray(
                rows[start : start + span + 1], dtype=float
            ).T
            dt = np.diff(tick) % 2**32 / TICKS_S
            speed = rpm * (np.pi / 30000)
            if (
                min(dt) < 2 / hz - gap
                or max(dt) > gap
                or min(abs(speed)) < limits["min_speed_rad_s"]
                or min(speed) * max(speed) < 0
                or max(abs(d)) > limits["max_d_ma"]
                or min(margin) < limits["min_headroom_mv"]
            ):
                continue

            def mean(y, dt=dt):
                return ((y[1:] + y[:-1]) / 2) @ dt / sum(dt)

            blocks.append(
                (
                    mean(speed),
                    (speed[-1] - speed[0]) / sum(dt),
                    mean(q) / 1000,
                    mean(v) / 1000,
                    mean(np.sign(q)),
                )
            )
    require(
        len(blocks) >= limits["min_windows"],
        f"Need more motion above {limits['min_speed_rad_s'] * 30 / np.pi:.2f} rpm with voltage headroom.",
    )
    w, a, i, v, sign = np.array(blocks).T
    require(
        min(-min(w), max(w)) > limits["min_bidirectional_rad_s"]
        and np.std(a) > limits["min_accel_std_rad_s2"],
        "Include acceleration and braking in both directions.",
    )
    result = {"Usable windows": len(blocks)}
    # These two regressions are independent. The acceleration gain is
    # observable directly in A and rad/s², even if Kt cannot be resolved.
    try:
        (ke, r, _, _), verr = regression([w, i, sign], v, limits)
        require(
            limits["min_kt_nm_a"] < 1.5 * ke < limits["max_kt_nm_a"]
            and 0 < r < electrical_limits["max_resistance_ohm"],
            "Vary the ramp rate and speed.",
        )
    except ValueError as exc:
        kt = None
        result["Back EMF fit"] = str(exc)
    else:
        # Amplitude-invariant dq with gearbox output speed.
        kt = 1.5 * ke
        result["Ideal output Kt · Nm/A"] = kt
        result["Voltage residual · V"] = verr
    try:
        (inv_gain, fc, viscous, bias), err = regression([a, np.sign(w), w], i, limits)
        require(
            inv_gain > 0 and fc >= 0 and viscous >= 0 and err < np.std(inv_gain * a),
            "Inertia or friction unresolved. Try stronger acceleration variation.",
        )
    except ValueError as exc:
        result["Motion fit"] = str(exc)
    else:
        result["Acceleration · rad/s²/A"] = 1 / inv_gain
        result["Current residual · mA"] = 1000 * err
        if kt is not None:
            result.update(
                {
                    "Installed inertia · kg m²": kt * inv_gain,
                    "Sliding friction · Nm": kt * fc,
                    "Viscous friction · Nm s/rad": kt * viscous,
                    "Load bias · Nm": kt * bias,
                }
            )
        else:
            result["Sliding current · A"] = fc
            result["Viscous current · A s/rad"] = viscous
    return result


def analyze(log, keys, *, vertical=False):
    schema = motor_schema.load()
    maximum = schema["history"]["max_fit_runs"]
    require(
        1 <= len(keys) <= maximum and len(set(keys)) == len(keys),
        f"Select one probe or up to {maximum} motion runs.",
    )
    runs = []
    for key in keys:
        rows = log.read(key)["runs"]
        require(len(rows) == 1, "Run unavailable.")
        runs.append(rows[0])
    if vertical:
        require(len(runs) == 1, "Choose one velocity run.")
        return gravity.history(runs[0], schema)
    if len(runs) == 1 and runs[0]["settings"]["mode"] == PROBE:
        run = runs[0]
        require(
            "trace" in run and run["outcome"] == "Idle",
            "No complete probe trace. Wait for download or repeat the test.",
        )
        require(
            not any(s["warnings"] & 64 for s in run["samples"]),
            "Voltage saturated. Discard this test.",
        )
        return electrical(run["trace"], schema)
    if len(runs) == 1 and runs[0]["settings"]["mode"] == LEARN:
        from robot.dashboard.pendulum_fit import identify

        return identify(runs[0])
    require(
        all(run["settings"]["mode"] not in (7, 8) for run in runs),
        "Use one Learn links trace for a two-link fit.",
    )
    return mechanical(runs, schema)
