"""Incipient traction loss for two spans with fixed total tension."""

from math import atan, cos, pi, tanh, tau

from robot.arm import bench

from .layout import LEAD, P

REFERENCE = bench.spec.load().capstan


def limit(radius, turns, mean, mu, lead=LEAD):
    # Helix curvature reduces the integrated normal force. Only the
    # circumferential component of the tension difference gives torque.
    c = cos(atan(lead / (tau * radius)))
    return 2 * mean * radius * 0.001 * c * tanh(pi * mu * turns * c)


def rows(d):
    n = 2 * d.half
    at_ref = limit(d.r, n, REFERENCE.preload, REFERENCE.friction, d.lead)
    mean = P.slip_target * REFERENCE.preload / at_ref
    delta = P.slip_target * 500 / d.r / cos(atan(d.lead / (tau * d.r)))
    return [
        "## Pinion slip estimate · not a torque limiter",
        "",
        (
            f"At {REFERENCE.preload:g} N mean per span and assumed μ {REFERENCE.friction:.2f}, "
            f"{n:.4f} turns predict {at_ref:.3f} N m on the pinion. "
            f"Exactly {P.slip_target:g} N m in this model requires {mean:.1f} N mean "
            f"({mean + delta:.1f} / {mean - delta:.1f} N). These are calculations only. Do not apply this preload to the prints."
        ),
        "",
        (
            f"At the {P.pretension:g} N bench case the prediction is "
            f"{limit(d.r, n, P.pretension, REFERENCE.friction, d.lead):.2f} N m. Even infinite friction gives at most "
            f"{2 * d.r * P.pretension / 1000:.2f} N m before slack."
        ),
        "",
        "| Turns | μ 0.05 | μ 0.10 | μ 0.15 |",
        "|---:|---:|---:|---:|",
        *[
            f"| {n + i:.3f} | "
            + " | ".join(
                f"{limit(d.r, n + i, REFERENCE.preload, m, d.lead):.2f}"
                for m in (0.05, 0.1, 0.15)
            )
            + " |"
            for i in range(-2, 3)
        ],
        "",
        "Sensitivity at reference mean, N m. Adjacent turns would require rechecking groove and span clearances.",
        "",
    ]
