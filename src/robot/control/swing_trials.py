"""Repeatable joint uncertainty draws for motor-only swing validation."""

import numpy as np

SEARCH = 2048
CHECK = 8192

# Engineering assumptions, not confidence intervals inferred from the fit.
RELATIVE = {
    "nm_a": 0.05,
    "drag_nm": 0.10,
    "rotor_kg_m2": 0.05,
    "lower_mass_g": 0.02,
    "upper_mass_g": 0.02,
    "joint_g": 0.02,
    "tip_g": 0.02,
}
DIMENSIONS = (
    "lower_mm",
    "upper_mm",
    "lower_length_mm",
    "upper_length_mm",
    "lower_od_mm",
    "upper_od_mm",
    "lower_overhang_mm",
)
DIMENSION_MM = 1.0
LAG_MS = 0.4
ZERO_DEG = 0.5
UPPER_DEG = 2.0
HINGE_NM = 0.0005
DAMPING = 0.0001
BIAS_NM = 0.001


def assumptions():
    return {
        "Torque constant": f"{RELATIVE['nm_a']:.0%}",
        "Motor drag": f"{RELATIVE['drag_nm']:.0%}",
        "Current lag": f"{LAG_MS} ms",
        "Link and attached masses": f"{RELATIVE['lower_mass_g']:.0%}",
        "Link dimensions": f"{DIMENSION_MM:g} mm",
        "Rotor inertia": f"{RELATIVE['rotor_kg_m2']:.0%}",
        "Hanging zero": f"{ZERO_DEG}°",
        "Upper starting tilt": f"{UPPER_DEG:g}°",
        "Hinge friction": f"{HINGE_NM * 1000:g} mN·m",
        "Hinge damping": f"{DAMPING * 1000:g} mN·m·s/rad",
        "Torque bias": f"{BIAS_NM * 1000:g} mN·m",
    }


def draw(v, simulation, step, batch=None):
    """Draw a fixed plant per release. Reserve stream zero for ranking."""
    n = SEARCH if batch is None else CHECK
    seed = np.random.SeedSequence(
        [simulation["seed"], 0 if batch is None else batch + 1]
    )
    rng, noise = map(np.random.default_rng, seed.spawn(2))
    actual = v.copy()
    for key, fraction in RELATIVE.items():
        actual[key] = v[key] * np.maximum(0, rng.normal(1, fraction, n))
    actual["lag_ms"] = np.maximum(0.001, rng.normal(v["lag_ms"], LAG_MS, n))
    actual["hinge_nm"] = np.abs(rng.normal(0, HINGE_NM, n))
    actual["hinge_damping_nm_s"] = np.abs(
        rng.normal(v["hinge_damping_nm_s"], DAMPING, n)
    )
    actual["bias_nm"] = rng.normal(v["bias_nm"], BIAS_NM, n)
    # Reject impossible pivot placements rather than changing the inertias
    # independently of the actual dimensions.
    pending = np.arange(n)
    for key in DIMENSIONS:
        actual[key] = np.empty(n)
    for _ in range(100):
        for key in DIMENSIONS:
            actual[key][pending] = rng.normal(v[key], DIMENSION_MM, len(pending))
        valid = np.logical_and.reduce([actual[key] > 0 for key in DIMENSIONS])
        valid &= (
            actual["lower_mm"] + actual["lower_overhang_mm"]
            <= actual["lower_length_mm"]
        )
        valid &= (actual["upper_mm"] > actual["upper_length_mm"] / 2) & (
            actual["upper_mm"] <= actual["upper_length_mm"]
        )
        pending = np.flatnonzero(~valid)
        if not len(pending):
            break
    else:
        raise ValueError(
            "Cannot sample plausible link dimensions. Check the installed geometry."
        )

    state = np.zeros((4, n))
    est = np.zeros_like(state)
    est[0] = rng.uniform(-1, 1, n) * step * simulation["start_counts"]
    bias = np.deg2rad(rng.normal(0, ZERO_DEG, n))
    state[0] = est[0] + bias
    state[1] = np.deg2rad(rng.normal(0, UPPER_DEG, n))
    return actual, state, est, bias, noise


def breakdown(v, actual, bias, upper, lost, settled):
    """Within each row all other parameters still vary. Rows overlap."""
    groups = {}
    for label, values in (
        ("Torque", actual["nm_a"] - v["nm_a"]),
        ("Lag", actual["lag_ms"] - v["lag_ms"]),
        ("Motor drag", actual["drag_nm"] - v["drag_nm"]),
        ("Hinge friction", actual["hinge_nm"] - np.median(actual["hinge_nm"])),
        ("Zero error", np.abs(bias) - np.deg2rad(ZERO_DEG)),
        ("Upper tilt", np.abs(upper) - np.deg2rad(UPPER_DEG)),
    ):
        for direction, mask in (("below", values < 0), ("at or above", values >= 0)):
            if not mask.any():
                continue
            threshold = {
                "Hinge friction": "median",
                "Zero error": f"{ZERO_DEG}°",
                "Upper tilt": f"{UPPER_DEG:g}°",
            }.get(label, "model")
            groups[f"{label} {direction} {threshold}"] = {
                "trials": int(mask.sum()),
                "lost": int(lost[mask].sum()),
                "wins": int(settled[mask].sum()),
            }
    return groups
