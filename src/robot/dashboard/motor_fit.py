"""Offline estimates from the paired drive. No control or settings writes."""

import numpy as np

from robot import firmware_limits
from robot.dashboard import motor_schema
from robot.dashboard.motor_policy import TICKS_S
from robot.xdrive import require

DT = 1 / TICKS_S
TERMS = 4  # unit: regression columns including the constant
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
    require(i1 != i0, "The current never stepped between levels.")
    v0, v1 = levels(volts)
    resistance = (v1 - v0) / (i1 - i0)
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
    # Quality is reported, not judged. A moving rotor, a voltage rail or
    # unsettled levels bias the estimates.
    level_error = np.max(abs(np.array([i0, i1]) * 1000 - level_ma[:2]))
    result = {
        "R effective · Ω": resistance,
        "Lq effective · µH": inductance * 1e6,
        "Flux fit error · %": 100 * error,
        "Flux fit R²": 1 - error**2,
        "Rotor travel · counts": int(np.ptp(position)),
        "Peak q voltage · mV": int(np.max(abs(v))),
        "Level error · mA": float(level_error),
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
        result[f"Trial current_p · {hz} Hz"] = p
        result[f"Trial current_i · {hz} Hz"] = i
    return result


def regression(columns, y):
    """Least squares with its R² and condition number. Never refuses a fit."""
    x = np.column_stack(columns + [np.ones_like(y)])
    scale = np.linalg.norm(x, axis=0)
    require(np.all(scale > 0) and np.var(y) > 0, "A fitted quantity never varied.")
    fit = np.linalg.lstsq(x / scale, y, rcond=None)[0] / scale
    residual = y - x @ fit
    spread = np.var(y)
    r2 = 1 - np.var(residual) / spread if spread > 0 else float("nan")
    return fit, float(np.std(residual)), float(r2), float(np.linalg.cond(x / scale))


def back_emf(runs, schema):
    """Torque per amp from voltage against speed. Cross-checks the hardware."""
    limits = schema["identification"]["mechanical"]
    blocks = []
    for run in runs:
        rows = [
            (s["tick"], s["speed"], s["q"], s["vq_mv"], s["d"], s["headroom_mv"])
            for s in run["samples"]
            if s["state"] == "drive" and s.get("vq_mv") is not None
        ]
        # Keep the window duration fixed when combining different report rates.
        hz = run.get("poll_hz", schema["telemetry"]["poll_hz"])
        gap = run.get("gap_ticks", schema["telemetry"]["gap_ticks"]) / TICKS_S
        span = max(1, round(hz * limits["window_ms"] / 1000))
        for start in range(0, len(rows) - span, span):
            tick, rpm, q, v, d, margin = np.asarray(
                rows[start : start + span + 1], dtype=float
            ).T
            dt = np.diff(tick) % 2**32 / TICKS_S
            speed = rpm * (np.pi / 30000)
            if (
                max(dt) > gap
                or min(abs(speed)) < limits["min_speed_rad_s"]
                or min(speed) * max(speed) < 0
                # Unlike torque, q voltage includes a term in d current.
                or max(abs(d)) > limits["max_d_ma"]
                or min(margin) < limits["min_headroom_mv"]
            ):
                continue

            def mean(y, dt=dt):
                return ((y[1:] + y[:-1]) / 2) @ dt / sum(dt)

            blocks.append(
                (mean(speed), mean(q) / 1000, mean(v) / 1000, mean(np.sign(q)))
            )
    if len(blocks) <= TERMS:
        return None
    w, i, v, sign = np.array(blocks).T
    try:
        (ke, r, _, _), _, r2, condition = regression([w, i, sign], v)
    except ValueError:
        return None
    # Amplitude-invariant dq with gearbox output speed. Gear losses are extra.
    return {
        "nm_a": 1.5 * ke,
        "resistance": r,
        "r2": r2,
        "condition": condition,
        "windows": len(blocks),
    }


def analyze(log, key):
    """Current test or hanging sweep. Other motion goes to the fit workspace."""
    schema = motor_schema.load()
    runs = log.read(key)["runs"] if key else []
    require(len(runs) == 1, "Run unavailable.")
    (run,) = runs
    mode = run["settings"]["mode"]
    if mode == LEARN:
        from robot.dashboard.pendulum_fit import identify

        return identify(run)
    require(mode == PROBE, "Open the fit workspace for motion runs.")
    require(
        "trace" in run and run["outcome"] == "Idle",
        "No complete probe trace. Wait for download or repeat the test.",
    )
    require(
        not any(s["warnings"] & 64 for s in run["samples"]),
        "Voltage saturated. Discard this test.",
    )
    return electrical(run["trace"], schema)
