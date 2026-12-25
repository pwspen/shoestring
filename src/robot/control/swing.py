"""Plan from hanging in output radians. Only the base is driven."""

import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.optimize import least_squares

from robot import firmware_limits
from robot.control import pendulum, pendulum_rig, swing_trials

INTERVAL = 100
STRIDE = 20
# Reproducible fit-kit result of search(), in A. Revalidate on every build.
REFERENCE = np.array(
    [
        0.0,
        -0.689075113,
        -0.281086299,
        -0.266330262,
        -0.324279065,
        0.364463468,
        -0.20851064,
        0.22139988,
        -0.211499437,
        -0.078055577,
        0.812649603,
        0.962283893,
        0.933962251,
        0.999926996,
        0.980068767,
        0.745882557,
        0.427999536,
        0.213076889,
        -0.270395981,
        -0.924551665,
        -0.999886451,
        0.464083287,
        0.0,
    ]
)
SWING_MS = INTERVAL * (len(REFERENCE) - 1)  # original fit-kit firmware
MAX_SWING_MS = 5000
BALANCE_MS = 2000


def timed(cfg, catch_ms, balance_ms=BALANCE_MS):
    """Use the same balance window after every candidate's handoff."""
    if (
        type(catch_ms) is not int
        or not 2 * INTERVAL <= catch_ms <= MAX_SWING_MS
        or catch_ms % INTERVAL
        or balance_ms != BALANCE_MS
    ):
        raise ValueError("Invalid swing timing")
    return cfg | {
        "simulation": cfg["simulation"]
        | {"swing_ms": catch_ms, "duration_ms": catch_ms + balance_ms}
    }


def catch_time(cfg):
    return cfg["simulation"].get("swing_ms", SWING_MS)


def schedule_stride(cfg):
    # Keep at most 201 full rows in application flash, aligned to current knots.
    return 25 if catch_time(cfg) > 4000 else STRIDE


def knot_time(knots):
    return SWING_MS if knots is None else (len(knots) - 1) * INTERVAL


def advance(params, v, state, iq, dt):
    x, y, w, z = state
    a, b, d, g, h = params
    c = b * np.cos(x - y)
    s = b * np.sin(x - y)
    friction = v["hinge_damping_nm_s"] * (z - w) + v.get("hinge_nm", 0) * np.tanh(
        (z - w) / v["transition_rad_s"]
    )
    torque = (
        v["nm_a"] * iq
        - v["drag_nm"] * np.tanh(w / v["transition_rad_s"])
        - v["bias_nm"]
    )
    r = torque - g * np.sin(x) - s * z * z + friction
    t = s * w * w - h * np.sin(y) - friction
    det = a * d - c * c
    w = w + dt * (d * r - c * t) / det
    z = z + dt * (a * t - c * r) / det
    return x + dt * w, y + dt * z, w, z


def rollout(cfg, knots, ms):
    v = pendulum_rig.physical(cfg)
    params = pendulum_rig.mechanics(v)
    lag = 1 - np.exp(-ms / v["lag_ms"])
    iq = np.zeros(len(knots))
    state = (iq,) * 4
    frames = [state]
    for left, right in zip(knots.T, knots.T[1:]):
        for i in range(0, INTERVAL, ms):
            command = left + (right - left) * i / INTERVAL
            iq = iq + lag * (command - iq)
            state = advance(params, v, state, iq, ms / 1000)
            frames.append(state)
    return np.array(frames)


def speed_limit(cfg):
    trip = firmware_limits.load()["motion"]["speed_trip_mrpm"] / 1000
    return min(cfg["motor"]["speed_limit_rpm"], trip)


def exposure_budget():
    """Derating threshold in A² ms."""
    limits = firmware_limits.load()
    return (
        limits["protection"]["exposure_budget"]
        * 1e-6
        * limits["motion"]["derate_permille"]
        * 0.001
    )


def search(cfg, progress=None, *, seed=42, legacy=False):
    """Only reproduce the old objective for previously identified original builds."""
    m = cfg["motor"]
    peak = m["current_limit_a"]
    rpm = m["speed_limit_rpm"] if legacy else speed_limit(cfg)
    sustained = cfg["assembly"]["sustained_ma"] / 1000
    budget = exposure_budget()
    if not legacy:
        # Alternate a gentle search with a wider one. These are sampling
        # bounds only. Replays always use the actual controller settings.
        if seed % 2 == 0:
            peak = min(peak, 1.0)
            rpm = min(rpm, 60)
        else:
            peak = min(peak, 2 * np.sqrt(sustained**2 + budget / catch_time(cfg)))
    speed = rpm * np.pi / 30
    n = catch_time(cfg) // INTERVAL - 1
    rng = np.random.default_rng(seed)
    mean = np.zeros(n)
    std = np.full(n, peak * 0.65)

    def knots(batch):
        return np.pad(batch, ((0, 0), (1, 1)))

    def residual(batch, ms):
        frames = rollout(cfg, knots(batch), ms)
        x, y, w, z = frames[-1]
        excess = np.maximum(0, np.abs(frames[:, 2]) - speed * 0.92)
        if legacy:
            y = y % (2 * np.pi)
        # The catch interpolates to +pi, so an extra revolution is an error.
        errors = np.vstack(
            [
                x - np.pi,
                y - np.pi,
                w / 5,
                z / 6,
                excess.max(axis=0) * 0.7,
                batch.T * 0.003,
            ]
        )

        if legacy or peak <= sustained:
            return errors
        # Trapezoidal upper bound for the piecewise linear commands with
        # zero endpoints. Leave headroom for feedback and the catch.
        heat = INTERVAL * np.maximum(0, batch**2 - sustained**2).sum(axis=1)
        return np.vstack([errors, np.maximum(0, heat / budget - 0.8) * 5])

    best = np.inf
    winner = None
    for i in range(50):
        samples = np.clip(rng.normal(mean, std, (512, n)), -peak, peak)
        with np.errstate(over="ignore", invalid="ignore"):
            err = residual(samples, 10)
            scores = (err**2).sum(axis=0)
        if not np.isfinite(scores).any():
            break
        order = scores.argsort()
        elite = samples[order[:24]]
        mean = elite.mean(axis=0)
        std = elite.std(axis=0) + 0.005 * peak
        if scores[order[0]] < best:
            best = scores[order[0]]
            winner = elite[0]
            if progress:
                progress(i + 1, knots(winner[None])[0])
    if winner is None:
        raise ValueError(
            "No finite trajectory. Check the installed link and motor values."
        )
    # Refine the elite at shorter steps, batching the finite differences.
    for ms in (5, 1):

        def fun(u, ms=ms):
            return residual(u[None], ms)[:, 0]

        def jac(u, ms=ms):
            e = 1e-6
            r = residual(np.vstack([u, u + np.eye(n) * e]), ms)
            return (r[:, 1:] - r[:, :1]) / e

        sol = least_squares(fun, winner, jac=jac, bounds=(-peak, peak), max_nfev=55)
        winner = sol.x
        if progress:
            progress(51 if ms == 5 else 52, knots(winner[None])[0])
    return knots(winner[None])[0].round(9)


def linearize(cfg, knots):
    """Nominal states, commands, applied currents and one-step derivatives."""
    m = cfg["motor"]
    rig = pendulum_rig.physical(cfg)
    params = pendulum_rig.mechanics(rig)
    path = rollout(cfg, knots[None], 1)[:, :, 0]
    end = len(path) - 1
    total = cfg["simulation"]["duration_ms"]
    if (
        end != catch_time(cfg)
        or total % schedule_stride(cfg)
        or total - end < cfg["simulation"]["settle_ms"]
    ):
        raise ValueError(
            "Allow time for swing-up and settling, in whole schedule intervals."
        )
    ref = np.tile([np.pi, np.pi, 0.0, 0.0], (total + 1, 1))
    ref[:end] = path[:-1]
    cmd = np.interp(np.arange(total + 1), np.arange(len(knots)) * INTERVAL, knots)
    iq = np.zeros_like(cmd)
    lag = 1 - np.exp(-1 / m["lag_ms"])
    for t in range(total):
        iq[t + 1] = iq[t] + lag * (cmd[t] - iq[t])
    x = ref[:-1].T

    def step(x, u):
        return np.array(advance(params, rig, x, u, 0.001)).T

    base = step(x, iq[1:])
    eps = 1e-6
    f = np.stack(
        [(step(x + col[:, None] * eps, iq[1:]) - base) / eps for col in np.eye(4)],
        axis=2,
    )
    u = (step(x, iq[1:] + eps) - base) / eps
    return ref, cmd, iq[1:], f, u


def legacy_gains(cfg, ref, f, drive, j):
    """Fixed four-state observer retained for offline comparisons."""
    # Treat passive acceleration as less certain over the full arc. The
    # near-upright map's low process noise makes drag errors accumulate.
    observer_cfg = cfg | {
        "observer": cfg["observer"]
        | {"hinge_torque_sigma_nm": cfg["observer"]["hinge_torque_sigma_nm"] * 6}
    }
    _, r, q, p = pendulum.covariances(observer_cfg, drive[None], j[None], False)
    p[1, 1] = np.deg2rad(0.2) ** 2
    observer = np.zeros_like(ref)
    for t, a in enumerate(f):
        p = a @ p @ a.T + q[0]
        gain = p[:, 0] / (p[0, 0] + r[0, 0])
        p -= gain[:, None] * p[:1]
        observer[t + 1] = gain
    return observer


def gain_spacing(cfg):
    # Share 320 intervals (plus two terminal rows) between tracking and
    # estimation to fit both i16 tables inside the 64 KiB application.
    rows = cfg["simulation"]["duration_ms"] // schedule_stride(cfg)
    available = 320 - catch_time(cfg) // schedule_stride(cfg)
    return (rows + available - 1) // available


def schedule(cfg, knots, *, legacy=False, persistent=True):
    """Quantized tracking and observer schedules as interpolated by the board."""
    from robot.control import swing_observer

    model = linearize(cfg, knots)
    ref, cmd, _, f, u = model
    total, end = len(f), catch_time(cfg)
    params = pendulum_rig.mechanics(pendulum_rig.physical(cfg))
    k, linear, drive, j = pendulum.design(cfg, params)
    reg = cfg["regulator"]
    cost = np.diag(
        np.deg2rad([reg["angle_deg"]] * 2 + [reg["velocity_deg_s"]] * 2) ** -2
    )
    penalty = reg["current_a"] ** -2
    p = solve_discrete_are(linear, drive[:, None], cost, [[penalty]])
    feedback = np.tile(k, (total + 1, 1))
    for t in reversed(range(end)):
        a, b = f[t], u[t]
        feedback[t] = b @ p @ a / (penalty + b @ p @ b)
        p = cost + a.T @ p @ (a - np.outer(b, feedback[t]))
    stride = schedule_stride(cfg)
    path = np.column_stack([ref, cmd, feedback])[::stride]
    if legacy:
        observer = legacy_gains(cfg, ref, f, drive, j)[::stride]
        packed, scale = pack(np.column_stack([path, observer]))
        return packed * scale
    gains = swing_observer.scheduled_gains(cfg, model, persistent=persistent)
    spacing = gain_spacing(cfg)
    indices = np.arange(0, len(path), spacing)
    # Tick one is the first available correction. Hold the last gain to run end.
    packed, scale = pack(gains[np.maximum(0, indices * stride - 1)])
    observer = np.column_stack(
        [np.interp(np.arange(len(path)), indices, col) for col in (packed * scale).T]
    )
    packed, scale = pack(path)
    return np.column_stack([packed * scale, observer])


def pack(rows):
    scale = np.maximum(np.max(np.abs(rows), axis=0), 1).astype(np.float32) / 32767
    return np.rint(rows / scale).astype(np.int16), scale


def validate(
    cfg, table, condition=None, n=64, *, batch=None, observer=None, trace=None
):
    """Run an unscored reference case or a joint Monte Carlo sample."""
    v = pendulum_rig.physical(cfg)
    params = pendulum_rig.mechanics(v)
    k = pendulum.design(cfg, params)[0]
    s, m = cfg["simulation"], cfg["motor"]
    step, sigma, current = pendulum.measurements(cfg)
    amp, vel = m["current_limit_a"], speed_limit(cfg) * np.pi / 30
    lag = 1 - np.exp(-1 / m["lag_ms"])
    if observer is None and table.shape[1] == 18:
        from robot.control.swing_observer import Observer

        observer = Observer(cfg, None)
    random = condition is None
    if random:
        actual, state, est, bias, rng = swing_trials.draw(v, s, step[0], batch)
        n = len(bias)
        noise = 1.0
    else:
        rng = np.random.default_rng(s["seed"])
        actual = v | {
            "hinge_nm": condition["hinge_nm"],
            "drag_nm": v["drag_nm"] * condition["drag_scale"],
            "nm_a": v["nm_a"] * condition["torque_scale"],
            "lag_ms": m["lag_ms"] * condition["lag_scale"],
        }
        state = np.zeros((4, n))
        est = np.zeros_like(state)
        bias = 0.0
        noise = np.full(n, float(condition["noise_scale"]))
        noise[0] = 0
    actual_params = pendulum_rig.mechanics(actual)
    actual_lag = 1 - np.exp(-1 / actual["lag_ms"])
    upper = state[1].copy()
    command = iq = filtered = heat = np.zeros(n)
    lost = np.zeros(n, bool)
    settled = ~lost
    peak_speed = 0
    peaks = np.zeros(n)
    stop = None
    frames = [[0.0] * 5]
    sustained = cfg["assembly"]["sustained_ma"] * 0.001
    budget = exposure_budget()
    reason = None
    catch = catch_time(cfg)
    stride = schedule_stride(cfg)
    for t in range(1, s["duration_ms"] + 1):
        i, r = divmod(t, stride)
        row = table[i].astype(float)
        if r:
            row += (table[i + 1] - row) * r / stride
        target = row[:4, None]
        iq = iq + actual_lag * (command - iq)
        ripple, encoder, meter = rng.normal(size=(3, n)) * noise
        applied = iq + ripple * v["ripple_ma"] / 1000
        state = np.array(advance(actual_params, actual, state, applied, 0.001))
        heat = heat + np.maximum(0, applied**2 - sustained**2)
        lower = step[0] * np.rint((state[0] - bias) / step[0] + encoder * sigma[0])
        measured = applied + meter * current
        if observer is None:
            filtered = filtered + lag * (command - filtered)
            filtered += cfg["observer"]["current_correction"] * (measured - filtered)
            est = np.array(advance(params, v, est, filtered, 0.001))
            est += row[9:, None] * (lower - est[0])
        else:
            est = observer(t, est, command, measured, lower, row[9:])
        # Avoid threaded BLAS dispatch for these four-row dot products.
        demand = -np.einsum("i,ij->j", row[5:9] if t < catch else k, est - target)
        if t < catch:
            demand += row[4]
        else:
            demand += v["drag_nm"] / v["nm_a"] * np.tanh(est[2] / v["transition_rad_s"])
        slew = m["slew_a_ms"]
        command = np.clip(np.clip(demand, -amp, amp), command - slew, command + slew)
        peaks = np.maximum(peaks, abs(command))
        peak_speed = max(peak_speed, abs(state[2, 0]))
        tracking = (
            np.maximum(abs(state[:2] - target[:2]), abs(est[:2] - target[:2]))
            >= np.deg2rad(s["fall_deg"])
        ).any(axis=0) | (abs(lower - target[0]) >= np.deg2rad(s["fall_deg"]))
        invalid = ~np.isfinite(state + est).all(axis=0)
        speed = abs(state[2]) >= vel
        if trace is not None:
            trace.record(t, state, est, lost, speed, heat >= budget)
        lost |= tracking | invalid | speed | (heat >= budget)
        if t == catch:
            near = np.deg2rad(cfg["regulator"]["angle_deg"])
            slow = np.deg2rad(cfg["regulator"]["velocity_deg_s"])
            for positions in (est, state):
                lost |= (abs(positions[:2] - np.pi) > near).any(axis=0) | (
                    abs(positions[2:]) > slow
                ).any(axis=0)
            if trace is not None:
                trace.caught = int((~lost).sum())
        if not random and lost[0] and stop is None:
            stop = t
            if invalid[0]:
                reason = "Nonfinite estimate or state"
            elif abs(state[2, 0]) >= vel:
                reason = f"Speed reached {speed_limit(cfg):g} rpm"
            elif heat[0] >= budget:
                reason = "Current exposure reached the derating threshold"
            elif tracking[0]:
                reason = "Tracking error reached the angle limit"
            else:
                reason = "Outside the catch angle or speed limits"
        if t > s["duration_ms"] - s["settle_ms"]:
            angle_ok = (abs(state[:2] - np.pi) < np.deg2rad(s["settle_deg"])).all(
                axis=0
            )
            speed_ok = (abs(state[2:]) < np.deg2rad(s["settle_deg_s"])).all(axis=0)
            settled &= angle_ok & speed_ok
            if trace is not None:
                trace.failed[0] |= ~angle_ok
                trace.failed[1] |= ~speed_ok
        if not random and t % STRIDE == 0 and stop is None:
            frames.append([*state[:, 0], command[0]])
        if lost.all():
            break
        state[:, lost] = est[:, lost] = 0
        command[lost] = 0
    if trace is not None:
        trace.failed[:, lost] = False
    if random:
        return {
            "trials": n,
            "lost": int(lost.sum()),
            "wins": int((settled & ~lost).sum()),
            "peak": round(float(np.median(peaks)), 3),
            "groups": swing_trials.breakdown(
                v, actual, bias, upper, lost, settled & ~lost
            ),
        }
    return {
        "trials": n,
        "lost": int(lost.sum()),
        "wins": int((settled & ~lost).sum()),
        "peak": round(float(np.median(peaks)), 3),
        "rpm": round(float(peak_speed * 30 / np.pi), 2),
        "frames": frames,
        "stop": stop,
        "reason": reason,
        "nominal": bool(settled[0] and not lost[0]),
    }


def evaluate(cfg, knots):
    """Use identical releases for every condition, retaining only the nominal trace."""
    table = schedule(cfg, knots)
    if not np.isfinite(table).all():
        raise ValueError("Nonfinite swing-up schedule. Check the installed mechanics.")
    matched = next(c for c in cfg["conditions"] if c["name"] == "Matched")
    nominal = validate(cfg, table, matched, 1)
    frames = nominal.pop("frames")
    return table, {"Matched": nominal, "Search": validate(cfg, table)}, frames


def firmware(cfg, params, table):
    """Flash-resident reference, feedback and observer gains, one row per stride."""
    reg = cfg["regulator"]
    m = cfg["motor"]
    if table.shape[1] != 18:
        raise ValueError("Adaptive gains required for firmware")
    spacing = gain_spacing(cfg)
    packed, scale = pack(table[:, :9])
    gains, gain_scale = pack(table[::spacing, 9:])
    end = catch_time(cfg) // schedule_stride(cfg)
    if not np.all(packed[end:, :9] == packed[end, :9]):
        raise ValueError("Expected a constant upright target and feedback")
    packed = packed[: end + 1]

    def literal(x):
        return str(np.float32(x))

    def row(values):
        return "[" + ", ".join(map(literal, values)) + "]"

    return [
        f"pub const SWING_MS: usize = {catch_time(cfg)};",
        f"pub const STRIDE: usize = {schedule_stride(cfg)};",
        f"pub const RUN_MS: usize = {cfg['simulation']['duration_ms']};",
        f"pub const START_RATE: f32 = {literal(cfg['simulation']['settle_deg_s'])}_f32.to_radians();",
        f"pub const CATCH_ANGLE: f32 = {literal(np.deg2rad(reg['angle_deg']))};",
        f"pub const CATCH_RATE: f32 = {literal(reg['velocity_deg_s'])}_f32.to_radians();",
        f"pub const PEAK: f32 = {literal(m['current_limit_a'])};",
        f"pub const LAG_MS: f32 = {literal(m['lag_ms'])};",
        f"pub const TORQUE_SIGMA: f32 = {literal(swing_trials.RELATIVE['nm_a'])};",
        f"pub const DRAG_SIGMA: f32 = {literal(swing_trials.RELATIVE['drag_nm'])};",
        f"pub const LAG_SIGMA: f32 = {literal(swing_trials.LAG_MS)};",
        f"pub const BIAS_SIGMA: f32 = {literal(swing_trials.BIAS_NM)};",
        f"pub const ZERO_SIGMA: f32 = {literal(np.deg2rad(swing_trials.ZERO_DEG))};",
        f"pub const GAIN_STRIDE: usize = {spacing * schedule_stride(cfg)};",
        "#[rustfmt::skip]",
        f"pub const GAIN_SCALE: [f32; 9] = {row(gain_scale)};",
        f"pub const NM_A: f32 = {literal(m['nm_a'])};",
        f"pub const MECHANICS: [f32; 5] = {row(params)};",
        "#[rustfmt::skip]",
        f"pub const SCALE: [f32; 9] = {row(scale)};",
        "#[rustfmt::skip]",
        f"pub static PATH: [[i16; 9]; {len(packed)}] = [",
        *("    " + str(values.tolist()) + "," for values in packed),
        "];",
        "#[rustfmt::skip]",
        f"pub static GAINS: [[i16; 9]; {len(gains)}] = [",
        *("    " + str(values.tolist()) + "," for values in gains),
        "];",
    ]
