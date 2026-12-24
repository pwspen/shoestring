"""Read-only uncertainty estimates and hypothetical motion comparisons."""

import math
from statistics import NormalDist

import numpy as np
from scipy.special import stdtrit

from robot.dashboard.motor_fit import regression
from robot.xdrive import require

Z95 = NormalDist().inv_cdf(0.975)


def covariance(x, residual, weights, information, ticks, horizon):
    """Moving block jackknife conditional on the final robust weights.

    Slide a deletion interval along the controller clock. The omitted rows
    change only at the boundaries below. Sum each block's influence with
    its actual duration so gaps do not connect unrelated motion.
    """
    times = np.concatenate((ticks, ticks + horizon))
    order = np.argsort(times)
    widths = np.diff(times[order]) / horizon
    active = widths > 0

    def running(values):
        return np.cumsum(np.concatenate((values, -values))[order], axis=0)[:-1][active]

    weighted = x * weights[:, None]
    block = running(weighted[:, :, None] * x[:, None, :])
    score = running(weighted * residual[:, None])
    # Refit without each block using the change in the normal equations.
    # Normalize by the full design to detect a loss of rank in any direction.
    basis = np.linalg.inv(np.linalg.cholesky(information))
    remaining = np.eye(6) - basis @ block @ basis.T
    require(
        np.min(np.linalg.det(remaining)) > 1e-10,
        "A single time block determines the fit. Need more varied motion.",
    )
    delta = np.linalg.solve(remaining, (score @ basis.T)[:, :, None])[:, :, 0] @ basis
    return delta.T @ (delta * widths[active, None])


def uncertainty(params, cov, resolved, blocks):
    """Delta method in gain, viscous, sliding, amplitude, up degrees, bias."""
    a, _, _, d, e, _ = params
    jac = np.eye(6)
    jac[0, 0] = -1000 / a**2
    radius = math.hypot(d, e)
    if radius:
        jac[3, 3:5] = np.array([d, e]) / radius
        jac[4, 3:5] = np.array([e, -d]) * (180 / math.pi) / radius**2
    display = jac @ cov @ jac.T
    # Approximate small-sample correction using the amount of usable motion,
    # rather than treating the overlapping windows as independent trials.
    critical = stdtrit(blocks - 1, 0.975)
    half = critical * np.sqrt(np.maximum(0, display.diagonal()))
    # An ellipse including zero gravity cannot establish a unique direction.
    eig = np.linalg.eigvalsh(cov[3:5, 3:5])
    hidden = set()
    if a <= critical * math.sqrt(max(0, cov[0, 0])):
        hidden.add(0)
    if not radius:
        hidden.add(3)
    if not resolved or radius**2 <= -2 * math.log(0.05) * eig[-1] or half[4] >= 180:
        hidden.add(4)
    return {
        "half95": [None if i in hidden else float(v) for i, v in enumerate(half)],
        "covariance": [
            [
                None if i in hidden or j in hidden else float(v)
                for j, v in enumerate(row)
            ]
            for i, row in enumerate(display)
        ],
    }


def gain_bits(information, design):
    """D-optimal log volume reduction for equal noise per usable window."""
    # det(F + B'B) / det(F) = det(I + (B L^-T)'(B L^-T)), F = L L'.
    scaled = design @ np.linalg.inv(np.linalg.cholesky(information)).T
    return float(
        np.linalg.slogdet(np.eye(6) + scaled.T @ scaled)[1] / (2 * math.log(2))
    )


def profile(span, legs, hz, angle, half, min_speed):
    """Two round trips with zero endpoint velocity and acceleration."""
    samples = []
    valid = []
    for i, seconds in enumerate(legs):
        u = np.arange(round(seconds * hz)) / (seconds * hz)
        displacement = span * (-1 if i % 2 else 1)
        theta = (
            angle
            + (span if i % 2 else 0)
            + displacement * u**3 * (10 - 15 * u + 6 * u**2)
        )
        speed = displacement * 30 * u**2 * (1 - u) ** 2 / seconds
        accel = displacement * 60 * u * (1 - u) * (1 - 2 * u) / seconds**2
        samples.append(
            np.column_stack(
                (
                    accel,
                    speed,
                    np.sign(speed),
                    np.sin(theta),
                    np.cos(theta),
                    np.ones_like(u),
                )
            )
        )
        valid.append(abs(speed) >= min_speed)
    motion = np.vstack(samples)
    # Match the observed triangular weighting and exclude reversal windows.
    width = half * 2 + 1
    if len(motion) < width:
        return motion, np.empty((0, 6))
    windows = np.lib.stride_tricks.sliding_window_view(motion, width, axis=0)
    keep = np.lib.stride_tricks.sliding_window_view(np.concatenate(valid), width).all(
        axis=1
    )
    triangle = (half - abs(np.arange(-half, half + 1))) / half**2
    return motion, windows[keep] @ triangle


def rank(model, data, params, cov, information, rms):
    """Rank hypothetical excursions. No command objects or hardware access."""
    cfg, settings = model.shadow, model.settings
    require(settings, "Run limits unavailable.")
    require(
        not settings["duration"] or 4 * cfg["leg_ms"] <= settings["duration"],
        "Candidate duration exceeds the run's drive timer.",
    )
    limits = model.limits
    q = data[:, 6] / 1000
    (ke, resistance, offset, bias), noise, _, _ = regression(
        [data[:, 1], q, np.sign(q)], data[:, 8] / 1000
    )
    # Candidates move the motor, so they still need a plausible plant.
    require(
        limits["min_kt_nm_a"] < 1.5 * ke < limits["max_kt_nm_a"] and resistance > 0,
        "Need a clearer voltage response to speed and current.",
    )
    # For the quintic, max normalized speed is 15/8 and max acceleration
    # is 10/sqrt(3). Limit excursions even between telemetry samples.
    leg = cfg["leg_ms"] / 1000
    speed = settings["speed"] * math.pi / 30000
    accel = settings["ramp"] * math.pi / 30000
    travel = math.radians(min(cfg["max_span_deg"], (settings["travel"] - 1) / 1000))
    require(travel > 0, "No travel available.")
    start = math.radians(model.previous.position / 1000)
    ranked = []
    rejected = set()
    for variation in (0, cfg["variation"]):
        slow, fast = leg * (1 + variation), leg * (1 - variation)
        legs = [slow, slow, fast, fast]
        cap = min(travel, speed * fast * 8 / 15, accel * fast**2 * math.sqrt(3) / 10)
        for span in (cap, -cap, cap / 2, -cap / 2):
            motion, design = profile(
                span, legs, model.hz, start, model.half, limits["min_speed_rad_s"]
            )
            if not len(design):
                rejected.add("speed too low for usable windows")
                continue
            current = motion @ params
            variance = np.sum((motion @ cov) * motion, axis=1)
            bound = abs(current) + Z95 * np.sqrt(rms**2 + np.maximum(variance, 0))
            peak = float(bound.max())
            # Conservative screen against continuous current even on short legs.
            if peak > min(settings["peak"], settings["sustained"]):
                rejected.add("predicted current above peak or sustained limit")
                continue
            voltage = float(
                (abs(ke * motion[:, 1] + bias) + resistance * bound / 1000).max()
                + abs(offset)
                + Z95 * noise
            )
            if voltage * 1000 + limits["min_headroom_mv"] >= settings["q_voltage"]:
                rejected.add("insufficient q voltage margin")
                continue
            bits = gain_bits(information, design)
            ranked.append(
                {
                    "span": math.trunc(math.degrees(span) * 100) / 100,
                    "slow": round(slow, 3),
                    "fast": round(fast, 3),
                    "bits": round(bits, 4),
                    "peak": math.ceil(peak),
                    "volts": round(voltage, 3),
                }
            )
    require(
        ranked, "No candidate passed. " + ", ".join(sorted(rejected)).capitalize() + "."
    )
    return {"candidates": sorted(ranked, key=lambda c: -c["bits"])}
