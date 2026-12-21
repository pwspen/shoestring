"""Offline estimates from the paired drive. No control or settings writes."""

import numpy as np

from robot.dashboard import gravity
from robot.xdrive import require

DT = 1 / 20000
LEVELS = np.array([80, 180, -80, -180])


def unpack(words):
    require(len(words) == 4096, "Incomplete current test")
    packed = np.asarray(words, dtype=np.int64)
    return (
        np.tile(np.repeat(LEVELS, 128), 8),
        ((packed & 4095) ^ 2048) - 2048,
        (((packed >> 12) & 4095) ^ 2048) - 2048,
        ((packed >> 24) ^ 128) - 128,
    )


def electrical(words):
    """Estimate effective q-axis R and L from equal-polarity step pairs."""
    target, q, v, position = unpack(words)
    require(np.ptp(position) <= 8, "Rotor moved. Back EMF would bias this fit.")
    require(np.max(abs(v)) < 990, "Voltage rail reached. Discard this test.")

    # Average seven periods after startup, then fold both polarities together.
    def fold(a):
        periods = a.reshape(8, 2, 256)[1:]
        return np.mean((periods[:, 0] - periods[:, 1]) / 2, axis=0)

    amps = fold(q) / 1000
    volts = fold(v) / 1000

    def levels(a):
        return a.reshape(2, 128)[:, -32:].mean(axis=1)

    i0, i1 = levels(amps)
    require(
        abs(i0 - 0.08) < 0.025 and abs(i1 - 0.18) < 0.025 and i1 - i0 > 0.065,
        "Current did not settle at both test levels.",
    )
    v0, v1 = levels(volts)
    resistance = (v1 - v0) / (i1 - i0)
    require(0.02 < resistance < 3, "Unreliable voltage difference between levels.")
    # Integrate the voltage increment after the 80 -> 180 mA step.
    # The next timer preload takes effect at the following apex. Approximate
    # the centered pulse by its mean, delayed 1 + 600/8400 sample periods.
    delta = amps[128:192] - i0
    u = volts[128:192] - v0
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
        0.00001 < inductance < 0.005 and error < 0.35,
        "Inductance fit is inconsistent. Check noise and settling.",
    )
    step = (amps[128:] - i0) / (i1 - i0)
    rise = (np.argmax(step >= 0.9) - np.argmax(step >= 0.1)) * DT
    overshoot = max(0.0, float(max(step) - 1))

    # Actual command-to-raw-current transfer on excited harmonics only.
    def spectrum(a):
        return np.fft.rfft(a.reshape(8, 512)[1:].mean(axis=0))

    ref = spectrum(target)
    bins = np.flatnonzero(abs(ref) > np.max(abs(ref)) * 0.025)
    ratio = abs(spectrum(q)[bins] / ref[bins])
    crossing = np.flatnonzero((ratio[:-1] >= 0.7071) & (ratio[1:] < 0.7071))
    result = {
        "R effective · Ω": resistance,
        "Lq effective · µH": inductance * 1e6,
        "Flux fit error · %": 100 * error,
        "Iq rise 10–90% · ms": rise * 1000,
        "Overshoot · %": overshoot * 100,
    }
    if len(crossing) and ratio[0] > 0.8:
        j = crossing[0]
        result["Iq −3 dB bracket · Hz"] = (
            f"{bins[j] / (512 * DT):.0f}–{bins[j + 1] / (512 * DT):.0f}"
        )
    else:
        result["Iq −3 dB bracket · Hz"] = "Unresolved"
    # PI zero cancels R/L in the ideal plant. Keep crossover low relative
    # to the sampling delay and 100 us feedback filter. Never auto-apply.
    omega = 2 * np.pi * 250
    if (
        overshoot < 0.25
        and error < 0.2
        and 0.01 <= inductance * omega <= 1
        and resistance * omega <= 2000
    ):
        result["Trial P · 250 Hz"] = round(inductance * omega, 2)
        result["Trial I · 250 Hz"] = round(resistance * omega)
    return result


def regression(columns, y):
    x = np.column_stack(columns + [np.ones_like(y)])
    scale = np.linalg.norm(x, axis=0)
    require(
        np.all(scale > 0) and np.linalg.cond(x / scale) < 40,
        "Need independent changes of speed and current.",
    )
    fit = np.linalg.lstsq(x / scale, y, rcond=None)[0] / scale
    residual = y - x @ fit
    require(
        np.std(y) > 1e-5 and np.std(residual) < 0.4 * np.std(y),
        "Poor fit. Use smooth unloaded runs in both directions.",
    )
    return fit, float(np.std(residual))


def mechanical(runs):
    """Use unwrapped short windows, excluding reversals, trips and saturation."""
    blocks = []
    for run in runs:
        require(
            run["outcome"] == "Idle" and run["settings"]["mode"] != 4,
            "Select only completed motion runs.",
        )
        rows = [
            (s["tick"], s["speed"], s["q"], s["vq_mv"], s["d"], s["headroom_mv"])
            for s in run["samples"]
            if s["state"] == "drive"
        ]
        for start in range(0, len(rows) - 5, 5):
            tick, rpm, q, v, d, margin = np.asarray(
                rows[start : start + 6], dtype=float
            ).T
            dt = np.diff(tick) % 2**32 / 20000
            speed = rpm * (np.pi / 30000)
            if (
                min(dt) < 0.01
                or max(dt) > 0.03
                or min(abs(speed)) < 0.12
                or min(speed) * max(speed) < 0
                or max(abs(d)) > 100
                or min(margin) < 30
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
    require(len(blocks) >= 30, "Need more motion above 1.15 rpm with voltage headroom.")
    w, a, i, v, sign = np.array(blocks).T
    require(
        min(w) < -0.2 and max(w) > 0.2 and np.std(a) > 0.4,
        "Include acceleration and braking in both directions.",
    )
    result = {"Usable windows": len(blocks)}
    # These two regressions are independent. The acceleration gain is
    # observable directly in A and rad/s², even if Kt cannot be resolved.
    try:
        (ke, r, _, _), verr = regression([w, i, sign], v)
        require(0.1 < 1.5 * ke < 3 and 0 < r < 3, "Vary the ramp rate and speed.")
    except ValueError as exc:
        kt = None
        result["Back EMF fit"] = str(exc)
    else:
        # Amplitude-invariant dq with gearbox output speed.
        kt = 1.5 * ke
        result["Ideal output Kt · Nm/A"] = kt
        result["Voltage residual · V"] = verr
    try:
        (inv_gain, fc, viscous, bias), err = regression([a, np.sign(w), w], i)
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
    require(
        1 <= len(keys) <= 8 and len(set(keys)) == len(keys),
        "Select one probe or up to eight motion runs.",
    )
    runs = []
    for key in keys:
        rows = log.read(key)["runs"]
        require(len(rows) == 1, "Run unavailable.")
        runs.append(rows[0])
    if vertical:
        require(len(runs) == 1, "Choose one velocity run.")
        return gravity.history(runs[0])
    if len(runs) == 1 and runs[0]["settings"]["mode"] == 4:
        run = runs[0]
        require(
            "trace" in run and run["outcome"] == "Idle",
            "No complete probe trace. Wait for download or repeat the test.",
        )
        require(
            not any(s["warnings"] & 64 for s in run["samples"]),
            "Voltage saturated. Discard this test.",
        )
        return electrical(run["trace"])
    return mechanical(runs)
