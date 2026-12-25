"""Shaft inverse dynamics. Angles increase with positive motor torque."""

import math

import numpy as np

from robot.dashboard import hardware
from robot.xdrive import require

MODELS = {
    "rigid": "Rigid load",
    "links": "Swinging links",
}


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
    b, d, h = (p[k] for k in hardware.LINKS[:3])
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


def prediction(model, m, p):
    """Current for this motion. The free link starts at rest, hanging down."""
    x = m.x - math.radians(p["down_deg"])
    load = hardware.load(p, model == "links")
    torque = load.torques(x, m.v, m.accel, m.dt) + hardware.drag(p).torques(m.v)
    require(np.all(np.isfinite(torque)), "Unstable model. Narrow the fit bounds.")
    return (torque + p["bias_nm"]) / p["nm_a"]
