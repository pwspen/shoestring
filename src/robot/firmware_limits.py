"""The XDrive firmware's limits, read from the file the firmware is built from.

Never restate one of these numbers in Python. Read it here, so an edit to
firmware/rust/limits.toml moves the dashboard and the firmware together.
"""

import functools
import math
import tomllib
import zlib
from html import escape
from pathlib import Path

from robot import protocol
from robot.xdrive import require

PATH = Path(__file__).resolve().parents[2] / "firmware/rust/limits.toml"
NAME = "firmware/rust/limits.toml"
# Unit conversions, not limits.
ROTOR_COUNTS = 16384  # unit: MT6701 counts per rotor turn
OUTPUT_COUNTS = ROTOR_COUNTS * 8  # unit: 8:1 gearbox
BUS_V_PER_COUNT = 3.3 * 19 / 4095  # unit: ADC behind a 19:1 divider
CYCLES_PER_US = 168  # unit: core clock
TRACE_FIELD = 2048  # unit: signed 12-bit Learn links trace displacement


@functools.cache
def _read(stamp):
    raw = PATH.read_bytes()
    # The board reports the CRC of both tables it was compiled from.
    crc = zlib.crc32(raw + protocol.PATH.read_bytes())
    return {"crc": crc, **tomllib.loads(raw.decode())}


def load():
    """Current limits. Re-read when either table changes."""
    stamps = [(p.stat().st_mtime_ns, p.stat().st_size) for p in (PATH, protocol.PATH)]
    return _read(tuple(stamps))


def ticks_per_ms():
    return load()["clock"]["ticks_per_s"] // 1000


def key(path):
    section, name = path.split(".")
    return load()[section][name]


def ceiling(value, path, setting, scale=1):
    """Require value <= the firmware key. Scale converts the key to value units."""
    cap = key(path)
    cap = cap[1] if isinstance(cap, list) else cap
    require(
        value <= cap * scale,
        f"{setting} = {value:g} exceeds the firmware limit {path} = {cap:g} "
        f"in {NAME}. Raise it there, rebuild and flash.",
    )


def span(value, path, setting, scale=1):
    low, high = key(path)
    require(
        low * scale <= value <= high * scale,
        f"{setting} = {value:g} is outside the firmware range {path} = "
        f"[{low:g}, {high:g}] in {NAME}. Change it there, rebuild and flash.",
    )


def window_counts():
    """Rotor counts in one 1 ms window at the speed trip, as limits.rs rounds."""
    return math.ceil(load()["motion"]["speed_trip_mrpm"] * OUTPUT_COUNTS / 60_000_000)


def learn_rate(hz):
    """Learn links rates divide 1 kHz and fit the 12-bit trace, as limits.rs."""
    return (
        type(hz) is int
        and 0 < hz <= 1000  # unit: rates divide the 1 kHz motion loop
        and 1000 % hz == 0
        and 1000 // hz * (window_counts() - 1) < TRACE_FIELD
    )


def learn_rates():
    return [hz for hz in range(1, 1001) if learn_rate(hz)]


def probe_level():
    """The probe's largest level, which the run's peak must cover."""
    return max(abs(x) for x in load()["probe"]["levels_ma"])


def bus_volts(adc):
    return round(adc * BUS_V_PER_COUNT, 1)


def check_profile(line):
    """Return None if the board was built from these tables, else why not."""
    fields = dict(f.split(b"=", 1) for f in line.split()[1:] if b"=" in f)
    if b"config" not in fields:
        return (
            f"This XDrive firmware predates {NAME} and {protocol.NAME}. Rebuild "
            "and flash before running the motor."
        )
    if int(fields[b"config"]) != load()["crc"]:
        return (
            f"The XDrive was built from a different {NAME} or {protocol.NAME}. "
            "Rebuild and flash so it matches the dashboard."
        )
    return None


def display():
    """Dashboard text for each firmware threshold, keyed by its placeholder."""
    lim = load()
    p, m, s, e, t = (
        lim[k] for k in ("protection", "motion", "session", "encoder", "timing")
    )
    probe = lim["probe"]
    tick = ticks_per_ms()
    low, high = lim["bus"]["start_adc"]
    bus = lim["bus"]["running_adc"]

    def us(cycles):
        return f"{cycles / CYCLES_PER_US:g} µs"

    def ms(ticks):
        return f"{ticks / tick:g} ms"

    levels = sorted({abs(x) for x in probe["levels_ma"]})
    return {
        "start_bus": f"{bus_volts(low)}–{bus_volts(high)} V",
        "bus_count": f"{bus[0]:,}–{bus[1]:,} counts",
        "rating": f"100% = {p['max_current_ma'] / 1000:g} A",
        "phase_margin": f"{p['phase_margin_ma']} mA",
        "axis_margin": f"{p['axis_margin_ma']} mA",
        # mA² × ms to A² × s.
        "exposure": f"{p['exposure_budget'] / 1e9:g} A²s",
        "tracking": ms(p["persist_samples"]),
        "response_floor": f"{p['response_min_ma']} mA",
        "response_ratio": f"{100 / p['response_ratio']:g}% of mean demand",
        "excess": f"{p['excess_q_ma']} mA",
        "d_stop": f"{p['track_d_ma']} mA",
        "slew": f"{m['slew_ma_per_ms']:g} A/s",
        "release_rate": f"{p['release_a_per_s']} A/s",
        "deadline": ms(p["release_samples"]),
        "settle": ms(p["release_tail_samples"]),
        "residual": f"{p['release_quiet_ma']} mA",
        "raw_speed": f"{window_counts()} counts / ms",
        "filtered_speed": f"{m['speed_trip_mrpm'] / 1000:g} rpm",
        "still": f"{s['stationary_counts']} counts",
        "ready_time": f"{s['stationary_ticks'] / tick / 1000:g} s",
        "acquisition": f"{e['startup_clean_ticks']} valid frames in {ms(e['startup_deadline_ticks'])}",
        "jump": f"{e['max_counts_per_carrier']} counts initially, then "
        f"{2 * e['max_counts_per_carrier']} per 100 µs",
        "noise": f"{lim['offsets']['noise_adc']} counts peak to peak",
        "renew": ms(s["keep_timeout_ticks"]),
        "aperture": us(t["latency_cycles"]),
        "pwm_period": f"{1000 / tick:g} µs ± {us(t['jitter_cycles'])}",
        "compute": us(t["compute_cycles"]),
        "total": us(t["total_cycles"]),
        "test_samples": f"{s['test_ticks']:,} PWM samples ({ms(s['test_ticks'])})",
        "probe_time": ms(lim["trace"]["samples"]),
        "probe_levels": " and ".join(f"±{x}" for x in levels) + " mA",
    }


def described():
    """(section, key, value, comment) for every line of limits.toml, in order."""
    section, out = None, []
    values = load()
    for line in PATH.read_text().splitlines():
        code, _, comment = line.partition("#")
        code = code.strip()
        if code.startswith("["):
            section = code.strip("[]")
        elif "=" in code:
            key = code.split("=")[0].strip()
            out.append((section, key, values[section][key], comment.strip()))
    return out


def html():
    """Every firmware limit as a definition list for the motor page."""
    rows = "".join(
        f"<div><dt>{escape(section)}.{escape(key)}</dt>"
        f"<dd>{escape(str(value))}{' · ' + escape(note) if note else ''}</dd></div>"
        for section, key, value, note in described()
    )
    return (
        f"<p>Compiled into the firmware from {NAME}. The board must report "
        f"CRC {load()['crc']} of this file and {protocol.NAME} before a run. "
        "Limits fixed in code are listed in firmware/rust/limits.md.</p>"
        f"<dl>{rows}</dl>"
    )
