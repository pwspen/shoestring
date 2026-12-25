"""Decode XDrive telemetry for the dashboard and Linux updater."""

from dataclasses import dataclass

from robot import firmware_limits
from robot.firmware_limits import ROTOR_COUNTS
from robot.xdrive import require


def in_range(value, bounds):
    low, high = bounds
    return low <= value <= high


STATES = ("idle", "test", "offsets", "drive", "stopping", "fault")
# RUST1 report layout, see telemetry.rs.
BASE = 26  # unit: fields in every report
TEACH = BASE + 1
LAB = BASE + 17
FLAG_BITS = 6  # unit: constraint flags
WARNING_BITS = 10  # unit: warning flags
EXPOSURE_SLACK = 50  # unit: per mille the tripping sample may overshoot the I²t budget

RUST_FAULTS = (
    "OK",
    "CONFIG",
    "ENCODER",
    "BUS",
    "PHASE",
    "VECTOR",
    "AXIS",
    "Q_REQUEST",
    "VOLTAGE",
    "PWM",
    "SPEED",
    "POSITION_TRAVEL",
    "TRACK_D",
    "Q_EXCESS",
    "Q_RESPONSE",
    "I2T",
    "DECAY",
    "LATE",
    "DEADLINE",
    "STALE",
    "DRIVER",
    "GAIN",
    "OFFSET",
    "NOISE",
    "GATE_STATE",
    "APERTURE",
    "COMMAND",
    "TIMEOUT",
    "USB",
    "UNCHECKED",
    "NO_HIGH",
    "SPI_ERROR",
    "WATCHDOG",
    "ENCODER_START",
    "ENCODER_PINS",
    "CAPTURE",
    "ESTIMATE",
)


# Same bit order as telemetry::pin_levels. Preserve both levels even for
# matching pins so a saved run can be inspected without the device.
PINS = ("PA8", "PA9", "PA10", "PB12", "PB13", "PB14", "PB15")


PIN_PHASES = (*STATES, "restart pause", "gate-off restart")
TIM1_MAX = 0xFFFF  # unit: 16-bit TIM1 register
RESTART_FIELDS = 20  # unit: tag, handoff count and three TIM1 snapshots of six words


def aperture_snapshot(word, *, mismatch=True):
    phase = (word >> 17) & 7
    actual = (word >> 20) & 0x7F
    expected = (word >> 27 & 1) * 8 | (word >> 28 & 1) * 0x70
    require(
        0 <= word < 2**29
        and phase != STATES.index("fault")
        and (actual != expected) == mismatch,
        "Invalid aperture snapshot",
    )

    def levels(mask):
        return {pin: (mask >> i) & 1 for i, pin in enumerate(PINS)}

    return {
        "phase": PIN_PHASES[phase],
        "count": word & 0xFFFF,
        "direction": "down" if word & (1 << 16) else "up",
        "actual": levels(actual),
        "expected": levels(expected),
    }


def restart_snapshot(fields):
    count, *words = map(int, fields)
    require(0 <= count <= TIM1_MAX, "Invalid restart count")
    stages = []
    pending = None
    for i, phase in enumerate(("test", "restart pause", "gate-off restart")):
        word, ccer, bdtr, *compare = words[i * 6 : (i + 1) * 6]
        registers = {"ccer": ccer, "bdtr": bdtr, "compare": compare}
        require(
            all(0 <= v <= TIM1_MAX for v in (ccer, bdtr, *compare)),
            "Invalid TIM1 readback",
        )
        if not word:
            if i == 2 and count:
                # The first pin check may have faulted. PINS has that sample.
                pending = registers
            else:
                require(
                    i and not any([ccer, bdtr, *compare]),
                    "Invalid missing restart stage",
                )
            continue
        pins = aperture_snapshot(word, mismatch=False)
        require(
            i == len(stages) and pins["phase"] == phase and not pins["actual"]["PB12"],
            "Invalid restart stage",
        )
        stages.append(pins | registers)
    require(
        (not count or len(stages) >= 2) and (count or len(stages) <= 2),
        "Invalid restart sequence",
    )
    return {"handoff": count or None, "stages": stages, "pending": pending}


@dataclass(frozen=True)
class Sample:
    tick: int
    state: str
    ready: int
    checked: int
    rotor: int
    position: int
    speed: int
    q: int
    d: int
    target: int
    bus: int
    work: int
    run: int
    warnings: int
    fault: str
    vd_mv: int
    vq_mv: int
    qe: int
    de: int
    disturbance_mrad_s2: int
    headroom_mv: int
    exposure_permille: int
    constraints: int
    reference_mrpm: int
    gate_off: bool
    lab: dict | None = None
    teach: int | None = None
    epoch: int | None = None
    origin: int | None = None
    balance_design: int | None = None
    learning: bool = False
    tunable: bool = False
    upper_mdeg: int | None = None
    formula_target: int | None = None
    formula_checked: bool = False
    aperture: dict | None = None
    restart: dict | None = None
    # Added by the dashboard, see mechanism.py. The board never sends these.
    shaft_mdeg: int | None = None
    link_mdeg: int | None = None
    pose_marked: bool = False
    # Modeled disturbance in mrad/s², see disturbance.py.
    parts: dict | None = None

    @classmethod
    def parse(cls, line):
        fields = line.split()
        restart = None
        if (
            len(fields) >= BASE + RESTART_FIELDS
            and fields[-RESTART_FIELDS] == b"RESTART"
        ):
            restart = restart_snapshot(fields[1 - RESTART_FIELDS :])
            fields = fields[:-RESTART_FIELDS]
        aperture = None
        if fields[-2:-1] == [b"PINS"]:
            aperture = aperture_snapshot(int(fields[-1]))
            fields = fields[:-2]
        lab = teach = design = upper = epoch = origin = None
        if fields[-3:-2] == [b"REF"]:
            epoch, origin = map(int, fields[-2:])
            fields = fields[:-3]
            require(
                len(fields) >= BASE
                and fields[2] in (b"0", b"3")
                and fields[4] == b"1"
                and 0 <= epoch < 2**32
                and -(2**31) <= origin < 2**31,
                "Invalid encoder reference",
            )
        formula_checked = (
            len(fields) in (TEACH + 1, TEACH + 4) and fields[-1] == b"PATH"
        )
        if formula_checked:
            require(fields[2] == b"0" and fields[4] == b"1", "Invalid formula check")
            fields.pop()
        formula_target = None
        if len(fields) in (BASE + 2, BASE + 5) and fields[-2] == b"PATH":
            formula_target = int(fields[-1])
            require(
                fields[2] == b"3" and abs(formula_target) < 2**31,
                "Invalid formula target",
            )
            fields = fields[:-2]
        tunable = False
        learning = False
        if len(fields) in (BASE + 3, TEACH + 3) and fields[-3] in (
            b"BAL",
            b"LEARN",
            b"LEARN2",
        ):
            learning = fields[-3] in (b"LEARN", b"LEARN2")
            tunable = fields[-3] == b"LEARN2"
            design, angle = map(int, fields[-2:])
            require(
                0 <= design < 2**32
                and -(2**31) <= angle < 2**31
                and (
                    (
                        len(fields) == TEACH + 3
                        and fields[2] == b"0"
                        and fields[4] == b"1"
                    )
                    or (len(fields) == BASE + 3 and fields[2] in (b"3", b"4", b"5"))
                ),
                "Invalid balance telemetry",
            )
            if fields[2] != b"0":
                upper = angle
            fields = fields[:-3]
        lim = firmware_limits.load()
        if len(fields) == TEACH and fields[2] == b"0" and fields[4] == b"1":
            teach = int(fields.pop())
            require(-(2**31) <= teach < 2**31, "Invalid teaching count")
        if len(fields) == LAB and fields[BASE] == b"LAB":
            tick, event, requested, masked, peak, recovery, *estimates = map(
                int, fields[BASE + 1 :]
            )
            # Requests are in µA, rounded, within the current ceiling.
            push = lim["protection"]["max_current_ma"] * 1000 + 1
            require(
                fields[2] == b"3"
                and 0 < tick < 2**31
                and 0 <= event < 2**31
                and abs(requested) <= push
                and abs(masked) <= push
                and 0 <= peak < 2**31
                and -1 <= recovery < 2**31
                and all(-(2**31) <= x < 2**31 for x in estimates),
                "Invalid playground telemetry",
            )
            lab = {
                "ms": tick,
                "event": event,
                "requested": requested,
                "masked": masked,
                "peak": peak,
                "recovery": recovery,
                "estimates": estimates[:5],
                "speeds": estimates[5:],
            }
            fields = fields[:BASE]
        require(len(fields) == BASE and fields[0] == b"RUST1", "Invalid Rust report")
        tick, state, *base, disturbance, headroom, exposure, flags, ramp, off, code = (
            map(int, fields[1:])
        )
        require(
            0 <= state < len(STATES)
            and 0 <= code < len(RUST_FAULTS)
            and (aperture is None or RUST_FAULTS[code] == "APERTURE")
            and (STATES[state] == "fault") == (code != 0)
            and (
                off == int(STATES[state] in ("idle", "fault"))
                or (off == 1 and STATES[state] == "test")
            )
            and (restart is None or STATES[state] in ("idle", "fault"))
            and (not base[0] or state == 0)
            and 0 <= headroom <= lim["protection"]["max_axis_mv"]
            and 0 <= exposure <= 1000 + EXPOSURE_SLACK
            and 0 <= flags < 2**FLAG_BITS
            and abs(ramp) < 2**31,
            "Invalid Rust bench status",
        )
        sample = cls(
            tick,
            STATES[state],
            *base[:12],
            RUST_FAULTS[code],
            *base[12:],
            disturbance_mrad_s2=disturbance,
            headroom_mv=headroom,
            exposure_permille=exposure,
            constraints=flags,
            reference_mrpm=ramp,
            gate_off=bool(off),
            lab=lab,
            teach=teach,
            epoch=epoch,
            origin=origin,
            balance_design=design,
            learning=learning,
            tunable=tunable,
            upper_mdeg=upper,
            formula_target=formula_target,
            formula_checked=formula_checked,
            aperture=aperture,
            restart=restart,
        )
        require(
            0 <= sample.tick < 2**32
            and 0 <= sample.run < 2**32
            and 0 <= sample.rotor < ROTOR_COUNTS
            and 0 <= sample.warnings < 2**WARNING_BITS
            and -(2**31) <= disturbance < 2**31
            and 1 <= sample.qe < 2**31
            and 1 <= sample.de < 2**31
            and sample.ready in (0, 1)
            and sample.checked in (0, 1)
            and (
                code
                or (
                    in_range(sample.bus, lim["bus"]["running_adc"])
                    and 0 < sample.work < lim["timing"]["total_cycles"]
                )
            ),
            "Invalid Rust feedback",
        )
        return sample
