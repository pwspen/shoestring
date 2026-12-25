"""Shaft inverse dynamics. Angles increase with positive motor torque."""

import math

import numpy as np

from robot.dashboard import hardware, pendulum_fit
from robot.xdrive import require

MODELS = {
    "rigid": "Rigid load",
    "linear": "Small-angle links",
    "nonlinear": "Nonlinear links",
}
LINKS = ("coupling", "upper_inertia", "upper_gravity", "hinge_damping_nm_s")
CACHED = 8  # unit: link motions kept per run


def available(kind):
    """The links exist only on the pendulum."""
    return MODELS if kind == hardware.PENDULUM else {"rigid": MODELS["rigid"]}


def parameters(setup):
    """Label, start, bounds and default method of every term."""
    kind, rig = setup["kind"], setup["values"]
    p = hardware.dynamics(setup)
    a, g = p["inertia"], p["gravity_nm"]
    # A bare rotor has no heavy side to locate.
    load = "fixed" if kind == "motor" else "fit"
    # Bounds are editable fit initializers, never motor limits.
    spec = {
        "down_deg": ("Down · °", 0, -180, 180, load),
        "gravity_nm": ("Gravity · N·m", g, 0, max(0.5, 3 * g), load),
        "inertia": ("Inertia · kg·m²", a, 0, 3 * a, "fit"),
        "drag_nm": (
            "Motor drag · N·m",
            rig["drag_nm"],
            0,
            max(0.5, rig["drag_nm"] * 3),
            "fit",
        ),
        "viscous": (
            "Viscous drag · N·m·s/rad",
            p["viscous"],
            0,
            max(0.5, 3 * p["viscous"]),
            "fit",
        ),
        "bias_nm": ("Constant bias · N·m", p["bias_nm"], -0.5, 0.5, "fit"),
        "low_speed_nm": (
            "Extra drag below 2 rpm · N·m",
            p["low_speed_nm"],
            0,
            max(0.5, 3 * p["low_speed_nm"]),
            "fixed",
        ),
        "transition_rad_s": (
            "Drag transition · rad/s",
            rig["transition_rad_s"],
            0.001,
            2,
            "fixed",
        ),
        "nm_a": ("Torque constant · N·m/A", rig["nm_a"], 0.01, 3, "fixed"),
    }
    if kind != hardware.PENDULUM:
        return spec
    b, d, h = (p[k] for k in LINKS[:3])
    return spec | {
        "coupling": ("Inertia coupling · kg·m²", b, 0, 3 * b, "fixed"),
        "upper_inertia": ("Upper inertia · kg·m²", d, d / 3, 3 * d, "fixed"),
        "upper_gravity": ("Upper gravity · N·m", h, h / 3, 3 * h, "fixed"),
        "hinge_damping_nm_s": (
            "Hinge damping · N·m·s/rad",
            rig["hinge_damping_nm_s"],
            0,
            0.05,
            "fixed",
        ),
    }


def friction(speed, p):
    """Drag torque. disturbance.py has the same curve for single speeds."""
    level = p["drag_nm"] + p["low_speed_nm"] * np.exp(-((speed / hardware.KNEE) ** 2))
    return level * np.tanh(speed / p["transition_rad_s"]) + p["viscous"] * speed


def passive(x, v, accel, dt, p):
    """Integrate the unpowered link from rest at down, using measured base motion."""
    b, d, h, c = (p[k] for k in LINKS)
    w = y = 0.0
    reaction = np.empty_like(x)
    # Semi-implicit integration with substeps for slow telemetry.
    steps = math.ceil(dt / 0.005)
    step = dt / steps
    for i, (angle, speed, a) in enumerate(
        zip(x.tolist(), v.tolist(), accel.tolist(), strict=True)
    ):
        for j in range(steps):
            delta = angle + speed * j * step - y
            sine, cosine = math.sin(delta), math.cos(delta)
            damping = c * (speed - w)
            alpha = (b * (sine * speed**2 - cosine * a) - h * math.sin(y) + damping) / d
            if j == 0:
                reaction[i] = b * (cosine * alpha + sine * w * w) + damping
            w += step * alpha
            y += step * w
    return reaction


def swing(m, x, p):
    """Link reaction. Only the zero and link terms change it, so keep a few."""
    key = (p["down_deg"], *(p[k] for k in LINKS))
    if key not in m.links:
        while len(m.links) >= CACHED:
            del m.links[next(iter(m.links))]
        m.links[key] = passive(x, m.v, m.accel, m.dt, p)
    return m.links[key]


def prediction(model, m, p):
    x = m.x - math.radians(p["down_deg"])
    torque = p["inertia"] * m.accel + friction(m.v, p) + p["bias_nm"]
    if model == "linear":
        # A constant shaft offset changes lower gravity, not hinge forcing.
        x = x - math.tau * round(x[0] / math.tau)
        b, d, h, c = (p[k] for k in LINKS)
        y = pendulum_fit.hinge(x - x[0], b / d, h / d, c / d, m.dt)
        w = np.gradient(y, m.dt)
        torque += p["gravity_nm"] * x + b * np.gradient(w, m.dt) + c * (m.v - w)
    else:
        torque += p["gravity_nm"] * np.sin(x)
        if model == "nonlinear":
            torque += swing(m, x, p)
    require(np.all(np.isfinite(torque)), "Unstable model. Narrow the fit bounds.")
    return torque / p["nm_a"]
