"""Check electrical alignment using an independent three-winding RL model."""

import math
import random
import unittest

from robot import xdrive_alignment as align


def simulated(pairs=21, zero=1.2, reverse_error=0, noise=2.0):
    rng = random.Random(42)
    rows = []
    # One rotor revolution in each direction. Cross wrap at nonzero speed.
    start = 14500.0
    for i in range(align.ROWS):
        step = 0 if i < 300 or i >= 1580 else 1 if i < 940 else -1
        speed = step * math.tau / 2.56
        offset = zero + (reverse_error if step < 0 else 0)
        theta = start * align.RAD * pairs - offset

        def adc(phase, time, speed=speed, theta=theta):
            # e = d(flux)/dt. The induced current opposes the EMF.
            bias = 1998.9 if phase == 1 else 1960.2
            emf = -0.005 * pairs * speed * math.sin(theta - phase * math.tau / 3)
            current = -emf / 0.35 * (1 - math.exp(-time * 0.35 / 0.000225))
            return round(bias + current * 1000 / align.MA + rng.gauss(0, noise))

        samples = [adc(phase, t) for t in (0, 0.000125, 0.000175) for phase in (1, 2)]
        rows.append(
            (round(start) % 16384, round(start + step * 1.28) % 16384, *samples)
        )
        start += step * 25.6
    return rows


def log(rows):
    lines = [
        "XDRIVE DFU1 GATE_OFF align",
        "ALIGN next=DONE ready=0 last=BRAKE count=2000 ticks=160000 minWidth=33598 maxWidth=33604 peakA=24 peakB=18 peakC=19",
        "DRV_RUN verified80=1 words=12 skipped=12 rx=8000/0/801/1400/1800/0/0/180C/1400/801/180C/0",
        "ALIGN_ZERO count=2048 b=1999/1991/2006 c=1960/1951/1972 bus=1563/1554/1571",
    ]
    lines.extend(
        f"123.5\tALIGN_ROW {i} " + " ".join(map(str, row)) for i, row in enumerate(rows)
    )
    for n in (200000, 220000):
        lines.extend(
            [
                "XDRIVE DFU1 GATE_OFF align",
                f"ADC_RUN n={n} good={n - 12} invalid=0 magnetic=0 overruns=0",
            ]
        )
    return lines


class AlignmentTest(unittest.TestCase):
    def test_direction_and_wrap(self):
        for pairs, zero in [(21, 1.2), (-21, 6.28)]:
            rows = simulated(pairs, zero)
            result = align.estimate(align.trace(log(rows)))
            self.assertEqual(result.direction * result.pole_pairs, pairs)
            self.assertLess(
                abs(math.remainder(result.zero_electric_rad - zero, math.tau)), 0.05
            )
            self.assertGreater(result.correlation, 0.85)

    def test_invalid_log(self):
        lines = log(simulated())
        for bad in (
            lines[:10],
            lines[:-3],
            lines + ["ADC_HALT reason=FAULT"],
            lines + ["ALIGN_ROW 0 0 0 0 0 0 0 0 0"],
            [line.replace("verified80=1", "verified80=0") for line in lines],
            [line.replace("180C", "1800") for line in lines],
            [line.replace("33598", "30000") for line in lines],
            [line.replace("overruns=0", "overruns=1") for line in lines],
        ):
            with self.assertRaises(ValueError):
                align.trace(bad)

    def test_no_fit(self):
        rows = simulated()
        for bad in (
            rows[:-1],
            rows[:940] + [rows[939]] * 1060,
            [rows[0]] * 2000,
            simulated(20),
            simulated(reverse_error=0.45),
            simulated(noise=9),
            [(a, b, x + 7, y, u, w, v, z) for a, b, x, y, u, w, v, z in rows],
            [(a, b, x, y, u, 1960, v, 1960) for a, b, x, y, u, _, v, _ in rows],
        ):
            with self.assertRaises(ValueError):
                align.estimate(bad)
