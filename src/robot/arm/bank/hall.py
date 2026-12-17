"""Ideal two-axis sensing at a point beside an axially magnetized cylinder."""

import csv
import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Sensor:
    name: str
    lateral: float  # magnet to Hall centre, mm
    alignment: float  # compression beyond the relaxed stop, mm
    preload: float  # mm


def variants(m):
    # Preserve the previous six-board geometry for the numerical comparison.
    yield Sensor("six boards", 8.3, 5, 1)
    yield Sensor("ring, original preload", m.ring.hall, m.study.alignment * 1000, 1)
    yield Sensor("ring", m.ring.hall, m.study.alignment * 1000, m.study.preload * 1000)


def field(m, lateral, dz):
    """Return (lateral, axial) field divided by remanence. Uniform magnet, μr=1.

    Integrate the two oppositely charged end discs. No steel, coil currents,
    nearby magnets, package offset, or field/noise limits in this model.
    """
    diameter, height = np.multiply(m.study.magnet, 1000)
    nodes, weights = np.polynomial.legendre.leggauss(8)
    radius = (nodes[:, None] + 1) * diameter / 4
    phi = np.arange(48) * math.tau / 48
    y = lateral - radius * np.cos(phi)
    xy = y * y + (radius * np.sin(phi)) ** 2
    area = weights[:, None] * diameter / 4 * radius / (2 * len(phi))
    by, bz = 0, 0
    for sign in (-1, 1):
        z = np.asarray(dz)[..., None, None] - sign * height / 2
        scale = sign * area / (xy + z * z) ** 1.5
        by = by + (scale * y).sum(axis=(-2, -1))
        bz = bz + (scale * z).sum(axis=(-2, -1))
    return by, bz


def sweep(m, sensor, loads):
    """Ideal parallel runs. Stopped readings carry zero local sensitivity."""
    rate = m.spring.rate / 2000  # N tendon force per mm
    compression = np.asarray(loads) / rate - sensor.preload
    stroke = np.clip(compression, 0, m.travel)
    dz = stroke - sensor.alignment
    step = 0.001
    y, z = field(m, sensor.lateral, dz[..., None] + np.array([-step, 0, step]))
    angle = np.arctan2(y, -z)
    slope = (angle[..., 2] - angle[..., 0]) / (2 * step * rate)
    slope = np.where((compression > 0) & (compression < m.travel), slope, 0)
    magnitude = np.hypot(y[..., 1], z[..., 1])
    # The useful field change for angle readout is perpendicular to B.
    return (
        stroke,
        np.degrees(angle[..., 1]),
        np.degrees(slope),
        magnitude,
        magnitude * slope,
    )


def write(m, path):
    loads = np.arange(0, 116, 0.5)
    with path.open("w", newline="") as f:
        out = csv.writer(f)
        out.writerow(
            [
                "layout",
                "tension_N",
                "travel_mm",
                "angle_deg",
                "deg_per_N",
                "B_over_Br",
                "perpendicular_B_over_Br_per_N",
            ]
        )
        for sensor in variants(m):
            for row in zip(loads, *sweep(m, sensor, loads), strict=True):
                out.writerow([sensor.name, *row])


def report(m):
    yield "## Hall sensitivity with two parallel tendon runs"
    yield ""
    yield "Ideal axial disc and two-axis field angle. The last column gives field change perpendicular to B per unit remanence at 10 N. Higher is better at equal field noise. Zero slope at a stop means the force is unobservable there."
    yield ""
    yield "| Layout | Lower stop N | Alignment N | 5 N °/N | 10 N °/N | 20 N °/N | 60 N °/N | 10 N ppm/N |"
    yield "|---|---:|---:|---:|---:|---:|---:|---:|"
    for sensor in variants(m):
        rate = m.spring.rate / 2000
        _, _, slope, _, gradient = sweep(m, sensor, [5, 10, 20, 60])
        yield (
            f"| {sensor.name} | {rate * sensor.preload:.2f} | {rate * (sensor.preload + sensor.alignment):.2f} | "
            + " | ".join(f"{s:.2f}" for s in slope)
            + f" | {gradient[1] * 1e6:.0f} |"
        )
    yield ""
    yield "No steel or noise model. Test the installed spring, stop pin, neighboring magnets, servo current, hysteresis and release threshold against a load cell. See hall.csv for the full sweep."
