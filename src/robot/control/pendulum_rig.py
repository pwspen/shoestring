"""Two uniform tubes, point masses at the hinge and tip, reflected motor inertia."""

import math

import numpy as np


def physical(cfg):
    """Flatten design inputs. Assembly overrides allow two different tubes."""
    a, t = cfg["assembly"], cfg["tube"]
    return {
        **{key: a[key] for key in ("lower_mm", "upper_mm", "lower_overhang_mm")},
        "joint_g": t["joint_g"],
        "tip_g": a.get("tip_g", 0),
        **{
            f"{side}_{key}": a.get(f"{side}_{key}", t[key])
            for side in ("lower", "upper")
            for key in ("length_mm", "mass_g", "od_mm")
        },
        **{
            key: cfg["motor"][key]
            for key in (
                "gear",
                "rotor_counts",
                "rotor_kg_m2",
                "nm_a",
                "drag_nm",
                "transition_rad_s",
                "lag_ms",
                "ripple_ma",
            )
        },
        "gravity": cfg["simulation"]["gravity"],
        "hinge_damping_nm_s": a.get("hinge_damping_nm_s", 0),
        "bias_nm": a.get("bias_nm", 0),
    }


def mechanics(v):
    """SI terms a,b,d of the mass matrix and g,h of the gravity vector."""
    lower, upper, over = (
        v[k] / 1000 for k in ("lower_mm", "upper_mm", "lower_overhang_mm")
    )
    joint, tip = v["joint_g"] / 1000, v["tip_g"] / 1000

    def tube(side, end):
        mass = v[f"{side}_mass_g"] / 1000
        length = v[f"{side}_length_mm"] / 1000
        radius = v[f"{side}_od_mm"] / 2000
        return mass, end - length / 2, mass * (length**2 / 12 + radius**2 / 2)

    m, r, i = tube("lower", lower + over)
    n, s, j = tube("upper", upper)
    a = i + m * r * r + (joint + n + tip) * lower**2 + v["rotor_kg_m2"] * v["gear"] ** 2
    b = lower * (n * s + tip * upper)
    d = j + n * s * s + tip * upper**2
    g = v["gravity"] * (m * r + (joint + n + tip) * lower)
    h = v["gravity"] * (n * s + tip * upper)
    return np.array([a, b, d, g, h])


def check_numbers(v):
    for key, x in v.items():
        if type(x) not in (int, float) or not math.isfinite(x):
            raise ValueError(f"Enter a finite number for {key}.")
        if key == "bias_nm":
            continue
        zero = key in (
            "lower_overhang_mm",
            "tip_g",
            "drag_nm",
            "ripple_ma",
            "hinge_damping_nm_s",
            "rod_offset_mm",
        )
        if x < 0 or (not zero and x == 0):
            raise ValueError(
                f"Check {key}. Expected a {'nonnegative' if zero else 'positive'} value."
            )
    if int(v["rotor_counts"]) != v["rotor_counts"]:
        raise ValueError("Use whole rotor_counts.")


def validate(v):
    check_numbers(v)
    if v["lower_mm"] + v["lower_overhang_mm"] > v["lower_length_mm"]:
        raise ValueError("Base to hinge plus overhang exceeds lower tube length.")
    if not v["upper_length_mm"] / 2 < v["upper_mm"] <= v["upper_length_mm"]:
        raise ValueError(
            "Hinge to tip must exceed half the upper tube length and fit the tube."
        )
    a, b, d, g, h = mechanics(v)
    if (
        not all(map(math.isfinite, (a, b, d, g, h, a * d, b * b)))
        or a * d <= b * b
        or min(g, h) <= 0
    ):
        raise ValueError("Check mass distribution and inertia for a hanging rig.")
