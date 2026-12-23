"""Offline near-upright double pendulum study. SI, absolute link angles."""

import argparse
import json
import tomllib
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are

from robot.control.pendulum_noise import measure

CONFIG = Path("motor-control/pendulum.toml")
OUTPUT = Path(__file__).parents[1] / "dashboard" / "pendulum.json"


def mechanics(cfg, lower, upper, tip, lower_overhang=0):
    t, m = cfg["tube"], cfg["motor"]
    length, mass = t["length_mm"] / 1000, t["mass_g"] / 1000
    joint = t["joint_g"] / 1000
    # Lower overhang extends past the hinge. Upper ballast sits at the tip.
    inertia = mass * (length**2 / 12 + (t["od_mm"] / 2000) ** 2 / 2)
    r, s = lower + lower_overhang - length / 2, upper - length / 2
    a = (
        inertia
        + mass * r * r
        + (joint + mass + tip) * lower**2
        + m["rotor_kg_m2"] * m["gear"] ** 2
    )
    b = lower * (mass * s + tip * upper)
    d = inertia + mass * s * s + tip * upper**2
    g = cfg["simulation"]["gravity"]
    return np.array(
        [
            a,
            b,
            d,
            g * (mass * r + (joint + mass + tip) * lower),
            g * (mass * s + tip * upper),
        ]
    )


def design(cfg, params):
    """Upright linearization, one base input, passive hinge. Semi-implicit Euler."""
    a, b, d, g, h = params
    dt = cfg["simulation"]["dt_ms"] / 1000
    inv = np.linalg.inv([[a, b], [b, d]])
    drive = np.vstack([dt**2 * inv, dt * inv])
    f = np.eye(4)
    f[:2, 2:] = dt * np.eye(2)
    f[:, :2] += drive @ np.diag([g, h])
    u = drive[:, 0:1] * cfg["motor"]["nm_a"]
    r = cfg["regulator"]
    weights = np.deg2rad([r["angle_deg"]] * 2 + [r["velocity_deg_s"]] * 2)
    cost = np.diag(weights**-2)
    penalty = np.array([[1 / r["current_a"] ** 2]])
    p = solve_discrete_are(f, u, cost, penalty)
    gain = np.linalg.solve(penalty + u.T @ p @ u, u.T @ p @ f)
    return gain[0], f, u[:, 0], drive[:, 1] - drive[:, 0]


def measurements(cfg):
    m, k, n = cfg["motor"], cfg["observer"], cfg["noise"]
    step = np.array(
        [2 * np.pi / (m["gear"] * m["rotor_counts"]), 2 * np.pi / k["hinge_counts"]]
    )
    return (
        step,
        np.array([n["rotor_counts"], k["hinge_sigma_counts"]]),
        n["moving_ma"] / 1000,
    )


def covariances(cfg, u, j, second):
    """Output model, measurement and process noise, and initial uncertainty."""
    k = cfg["observer"]
    step, sigma, current = measurements(cfg)
    h = np.array([[1.0, 0, 0, 0], [-1, 1, 0, 0]])[: 1 + second]
    r = np.diag((step * sigma) ** 2)[: len(h), : len(h)]
    q = np.einsum("ni,nj->nij", u, u) * (
        current**2 + (k["torque_sigma_nm"] / cfg["motor"]["nm_a"]) ** 2
    )
    q += np.einsum("ni,nj->nij", j, j) * k["hinge_torque_sigma_nm"] ** 2
    p = np.diag(
        [
            r[0, 0],
            np.deg2rad(k["initial_upper_deg"]) ** 2,
            *([np.deg2rad(k["initial_rate_deg_s"]) ** 2] * 2),
        ]
    )
    return h, r, q, p


def gains(cfg, designs, second):
    """Time-varying Kalman gains shared by trials. Hinge reads relative angle."""
    _, f, u, j = designs
    h, r, q, p = covariances(cfg, u, j, second)
    while True:
        p = f @ p @ f.transpose(0, 2, 1) + q
        cross = p @ h.T
        gain = cross @ np.linalg.inv(h @ cross + r)
        correction = np.eye(4) - gain @ h
        p = correction @ p @ correction.transpose(0, 2, 1) + gain @ r @ gain.transpose(
            0, 2, 1
        )
        yield gain.transpose(2, 1, 0)[:, :, :, None]


def simulate(cfg, geometries, condition, second, designs=None, *, fuse=False):
    """True states and observations are separate. Same releases and draws across designs."""
    m, s = cfg["motor"], cfg["simulation"]
    if designs is None:
        designs = tuple(map(np.array, zip(*(design(cfg, p) for p in geometries))))
    k, f, u, _ = designs
    update = gains(cfg, designs, second)
    step, sigma, current = measurements(cfg)
    dt = s["dt_ms"] / 1000
    n = s["trials"]
    rng = np.random.default_rng(s["seed"])
    state = np.zeros((4, len(geometries), n))
    state[:2] = np.deg2rad(rng.uniform(-s["release_deg"], s["release_deg"], (2, 1, n)))
    if "start_counts" in s:
        state[0] = rng.uniform(-s["start_counts"], s["start_counts"], n) * step[0]
    estimate = np.zeros_like(state)
    estimate[0] = step[0] * np.rint(
        state[0] / step[0] + rng.normal(size=n) * sigma[0] * condition["noise_scale"]
    )
    a, b, d, g, h = geometries.T[:, :, None]
    x, y, v, w = state
    amp = np.zeros_like(x)
    failed = np.zeros_like(x, bool)
    settled = np.ones_like(failed)
    peak = np.zeros_like(x)
    error = np.zeros_like(x)
    scale = condition["noise_scale"]
    spread = np.sqrt(np.maximum((sigma * scale) ** 2 - 1 / 12, 0))
    steps = int(s["duration_ms"] / s["dt_ms"])
    limit = np.deg2rad(s["fall_deg"])
    speed = m["speed_limit_rpm"] * np.pi / 30
    settle_angle = np.deg2rad(s["settle_deg"])
    settle_rate = np.deg2rad(s["settle_deg_s"])
    transition = m["transition_rad_s"]
    lag = 1 - np.exp(-s["dt_ms"] / m["lag_ms"])
    actual_lag = 1 - np.exp(-s["dt_ms"] / (m["lag_ms"] * condition["lag_scale"]))
    filtered = np.zeros_like(x)
    previous = np.zeros_like(x)
    # Controller predicts nominal smooth gearbox drag from its own velocity estimate.
    for i in range(steps):
        drag = m["drag_nm"] * np.tanh(estimate[2] / transition)
        command = drag / m["nm_a"] - np.einsum("ij,jik->ik", k, estimate)
        command = np.clip(command, -m["current_limit_a"], m["current_limit_a"])
        if "slew_a_ms" in m:
            if i == 0:
                command.fill(0)  # First feedback window precedes the first request.
            delta = m["slew_a_ms"] * s["dt_ms"]
            command = np.clip(command, previous - delta, previous + delta)
            previous = command
        amp += actual_lag * (command - amp)
        actual = amp + m["ripple_ma"] / 1000 * rng.standard_normal(n)
        np.maximum(peak, abs(amp), out=peak, where=~failed)
        joint = condition["hinge_nm"] * np.tanh((w - v) / transition)
        torque = actual * m["nm_a"] * condition["torque_scale"] - condition[
            "drag_scale"
        ] * m["drag_nm"] * np.tanh(v / transition)
        cross = b * np.cos(x - y)
        sine = b * np.sin(x - y)
        lower = g * np.sin(x) + torque + joint - sine * w * w
        upper = h * np.sin(y) - joint + sine * v * v
        det = a * d - cross**2
        v += dt * (d * lower - cross * upper) / det
        w += dt * (a * upper - cross * lower) / det
        x += dt * v
        y += dt * w
        failed |= (abs(x) > limit) | (abs(y) > limit) | (abs(v) > speed)
        state[:, failed] = 0
        z1, z2, iq = rng.standard_normal((3, n))
        # Use only measured Iq for the elapsed interval and encoder readings.
        measured = actual + current * scale * iq
        if fuse:
            filtered += lag * (command - filtered)
            filtered += cfg["observer"]["current_correction"] * (measured - filtered)
            measured = filtered
        estimate = np.einsum("ijk,kil->jil", f, estimate) + u.T[:, :, None] * (
            measured - drag / m["nm_a"]
        )
        gain = next(update)
        residual = step[0] * np.rint(x / step[0] + spread[0] * z1) - estimate[0]
        if second:
            relative = step[1] * np.rint((y - x) / step[1] + spread[1] * z2)
            estimate += gain[1] * (relative - estimate[1] + estimate[0])
        estimate += gain[0] * residual
        if "start_counts" in s:
            failed |= (abs(estimate[:2]) >= limit).any(axis=0)
        estimate[:, failed] = 0
        if i >= steps - int(s["settle_ms"] / s["dt_ms"]):
            settled &= (
                (abs(x) <= settle_angle)
                & (abs(y) <= settle_angle)
                & (abs(v) <= settle_rate)
                & (abs(w) <= settle_rate)
            )
            error += (estimate[1] - y) ** 2
    if not np.isfinite(estimate).all() or not np.isfinite(state).all():
        raise ArithmeticError("Non-finite pendulum state")
    good = ~failed & settled
    return [
        {
            "wins": int(ok.sum()),
            "lost": int(lost.sum()),
            "peak": round(float(np.median(amps)), 3),
            "rmse": round(
                float(
                    np.rad2deg(
                        np.sqrt(e[~lost].mean() / int(s["settle_ms"] / s["dt_ms"]))
                    )
                ),
                3,
            )
            if (~lost).any()
            else None,
        }
        for ok, lost, amps, e in zip(good, failed, peak, error)
    ]


def study(cfg):
    t = cfg["tube"]
    geometries = np.array(
        [
            mechanics(cfg, lower / 1000, h / 1000, m / 1000)
            for m in t["tip_g"]
            for h in t["upper_mm"]
            for lower in t["lower_mm"]
        ]
    )
    designs = tuple(map(np.array, zip(*(design(cfg, p) for p in geometries))))
    results = []
    validation = []
    check = {**cfg, "simulation": {**cfg["simulation"], **cfg["validation"]}}
    full = t["length_mm"] / 1000
    reference = np.array([mechanics(cfg, full, full, 0)])
    for condition in cfg["conditions"]:
        for second, fuse in [(False, False), (False, True), (True, False)]:
            data = simulate(cfg, geometries, condition, second, designs, fuse=fuse)
            results.append(data)
            validation.append(
                simulate(check, reference, condition, second, fuse=fuse)[0]
            )
            print(
                condition["name"],
                second,
                fuse,
                [
                    max(r["wins"] for r in chunk)
                    for chunk in np.array_split(data, len(t["tip_g"]))
                ],
                flush=True,
            )
    return {"config": cfg, "results": results, "validation": validation}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--history", type=Path)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    cfg = tomllib.loads(CONFIG.read_text())
    if args.history:
        cfg["noise"] = measure(args.history, cfg["history"])
    data = study(cfg)
    args.output.write_text(json.dumps(data, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
