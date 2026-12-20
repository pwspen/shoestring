"""Estimate electrical angle from a saved XDrive hand-turn test. No device I/O."""

import argparse
import cmath
import json
import math
import statistics
from dataclasses import asdict, dataclass
from pathlib import Path

COUNTS = 16384
ROWS = 2000
QUIET = 250
RAD = math.tau / COUNTS
MA = 3300 / (4095 * 0.04)


def delta(counts):
    return (counts + COUNTS / 2) % COUNTS - COUNTS / 2


@dataclass(frozen=True)
class Estimate:
    direction: int
    pole_pairs: int
    zero_electric_rad: float
    correlation: float
    runner_up: float
    disagreement_deg: float
    forward_samples: int
    reverse_samples: int
    b_noise_ma: float
    c_noise_ma: float


def trace(lines):
    """Allow repeated reports from one capture. Reject mixed or incomplete results."""
    rows = {}
    gates = 0
    done = None
    counters = []
    verified = False
    zero = False
    for line in lines:
        line = line.rstrip().split("\t")[-1]
        if line.startswith(("ADC_HALT", "ALIGN next=FAILED")):
            raise ValueError("Controller halted")
        if line.startswith("ALIGN_ROW "):
            _, key, *values = line.split()
            row = tuple(map(int, values))
            index = int(key)
            if (
                len(row) != 8
                or not 0 <= index < ROWS
                or rows.setdefault(index, row) != row
            ):
                raise ValueError("Malformed or conflicting trace")
        if line.startswith("ALIGN next=DONE "):
            if not line.startswith(
                "ALIGN next=DONE ready=0 last=BRAKE count=2000 ticks=160000 "
            ):
                raise ValueError("Unexpected final state")
            if done and line != done:
                raise ValueError("Changed alignment report")
            done = line
            timing = dict(pair.split("=") for pair in line.split()[1:])
            if (
                not 33096
                <= int(timing.get("minWidth", 0))
                <= int(timing.get("maxWidth", 0))
                <= 34104
            ):
                raise ValueError("Brake timing outside 200 ± 3 microseconds")
        if done:
            if line.startswith("DRV_RUN verified80=1 words=12 skipped=12 "):
                words = line.partition("rx=")[2].split("/")
                if (
                    len(words) != 12
                    or [int(words[i], 16) for i in (7, 10)] != [0x180C] * 2
                ):
                    raise ValueError("Missing 80x readbacks")
                verified = True
            if line.startswith("ALIGN_ZERO count=2048 "):
                zero = True
            if line == "XDRIVE DFU1 GATE_OFF align":
                gates += 1
            if line.startswith("ADC_RUN "):
                stats = dict(field.split("=") for field in line.split()[1:])
                if any(
                    stats.get(k) != "0" for k in ("overruns", "invalid", "magnetic")
                ):
                    raise ValueError("ADC or encoder errors")
                n = int(stats.get("n", -1))
                if (
                    n < 160000
                    or n - int(stats.get("good", -1)) != 12
                    or (counters and n <= counters[-1])
                ):
                    raise ValueError("Inconsistent ADC counters")
                counters.append(n)
    if gates < 2 or len(counters) < 2 or not verified or not zero or len(rows) != ROWS:
        raise ValueError("Missing brake trace, gain, offsets or gate-off confirmations")
    return [rows[i] for i in range(ROWS)]


def samples(rows):
    # Fit the initial generated current, before resistance and inductance
    # have time to rotate the short-circuit current vector appreciably.
    positions = []
    b, c = [], []
    for start, end, b0, c0, b3, c3, b4, c4 in rows:
        if not (
            0 <= start < COUNTS and 0 <= end < COUNTS and abs(delta(end - start)) <= 20
        ):
            raise ValueError("Bad encoder sample")
        if not all(1792 <= raw <= 2304 for raw in (b0, c0, b3, c3, b4, c4)):
            raise ValueError("ADC outside calibrated region")
        mid = start + delta(end - start) / 2
        if positions:
            step = delta(mid - positions[-1])
            if abs(step) > 90:
                raise ValueError("Discontinuous angle")
            mid = positions[-1] + step
        positions.append(mid)
        b.append((b3 + b4) / 2)
        c.append((c3 + c4) / 2)
    if max(positions[:QUIET]) - min(positions[:QUIET]) > 32:
        raise ValueError("Reference interval was moving")
    bz, cz = (statistics.mean(x[:QUIET]) for x in (b, c))
    # Open-bridge samples measure bias independently of generated current.
    # A shifting zero or stuck return can masquerade as a rotating vector.
    for channel, reference in ((2, bz), (3, cz)):
        for i in range(0, ROWS, QUIET):
            if (
                abs(
                    statistics.mean(r[channel] for r in rows[i : i + QUIET]) - reference
                )
                > 4
            ):
                raise ValueError("Shunt baseline drift")
    noise = [statistics.pstdev(x[:QUIET]) * MA for x in (b, c)]
    if max(noise) > 90:
        raise ValueError("Excessive stationary shunt noise")
    signals = []
    for i in range(QUIET + 2, len(rows) - 2):
        speed = (positions[i + 2] - positions[i - 2]) / 4
        if 8 <= abs(speed) <= 80:
            # Earlier A→B and A→C tests established negative raw return
            # deltas. Positive current here flows from inverter to winding.
            ib, ic = b[i] - bz, c[i] - cz
            current = complex(-ib - ic, (ib - ic) / math.sqrt(3))
            signals.append((positions[i] * RAD, speed, current))
    return signals, noise


def fit(signals, pairs):
    # i ≈ -j * k * electrical_velocity * exp(j * electrical_angle).
    # For each signed pole count correlate against that reference at zero
    # offset. The complex result's argument is minus the SimpleFOC zero.
    cross = 0j
    power = energy = 0.0
    for position, speed, current in signals:
        reference = (
            -1j * math.copysign(1, pairs) * speed * cmath.exp(1j * pairs * position)
        )
        cross += current * reference.conjugate()
        power += speed * speed
        energy += abs(current) ** 2
    if not power or not energy:
        raise ValueError("No generated signal")
    return cross / math.sqrt(power * energy)


def estimate(rows):
    if len(rows) != ROWS:
        raise ValueError("Incomplete trace")
    signals, noise = samples(rows)
    groups = [[s for s in signals if sign * s[1] > 0] for sign in (1, -1)]
    for group in groups:
        if (
            len(group) < 150
            or max(x for x, _, _ in group) - min(x for x, _, _ in group) < math.pi
        ):
            raise ValueError("Need at least half a rotor turn in each direction")
    candidates = {p: fit(signals, p) for p in range(-32, 33) if p}
    best, second = sorted(candidates, key=lambda p: abs(candidates[p]), reverse=True)[
        :2
    ]
    score = abs(candidates[best])
    runner = abs(candidates[second])
    if abs(best) != 21 or score < 0.65 or score - runner < 0.08:
        raise ValueError(
            f"Ambiguous fit, signed pole pairs {best}, scores {score:.3f}/{runner:.3f}"
        )
    forward, reverse = (fit(group, best) for group in groups)
    # A single phase can still correlate with part of a sinusoid.
    # Require a rotating vector with much less energy in the mirror direction.
    if abs(candidates[-best]) > 0.30 * score:
        raise ValueError("Excess mirror signal, check both shunts")
    gap = abs(math.degrees(cmath.phase(forward * reverse.conjugate())))
    if gap > 10 or min(abs(forward), abs(reverse)) < 0.60:
        raise ValueError(f"Inconsistent direction fits, gap {gap:.1f} degrees")
    zero = (-cmath.phase(forward / abs(forward) + reverse / abs(reverse))) % math.tau
    return Estimate(
        1 if best > 0 else -1,
        abs(best),
        zero,
        score,
        runner,
        gap,
        len(groups[0]),
        len(groups[1]),
        *noise,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    args = parser.parse_args()
    try:
        with args.capture.open() as f:
            result = estimate(trace(f))
    except (OSError, ValueError) as exc:
        parser.exit(1, f"Alignment inconclusive. {exc}\n")
    print(json.dumps(asdict(result), indent=2))


if __name__ == "__main__":
    main()
