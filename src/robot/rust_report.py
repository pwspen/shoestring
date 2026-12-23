"""Decode XDrive telemetry for the dashboard and Linux updater."""

from dataclasses import dataclass

from robot.xdrive import require

MAX_AXIS_MV = 9690
STATES = ("idle", "test", "offsets", "drive", "stopping", "fault")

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
    balance_design: int | None = None
    learning: bool = False
    tunable: bool = False
    upper_mdeg: int | None = None

    @classmethod
    def parse(cls, line):
        fields = line.split()
        lab = teach = design = upper = None
        tunable = False
        learning = False
        if len(fields) in (29, 30) and fields[-3] in (b"BAL", b"LEARN", b"LEARN2"):
            learning = fields[-3] in (b"LEARN", b"LEARN2")
            tunable = fields[-3] == b"LEARN2"
            design, angle = map(int, fields[-2:])
            require(
                0 <= design < 2**32
                and -(2**31) <= angle < 2**31
                and (
                    (len(fields) == 30 and fields[2] == b"0" and fields[4] == b"1")
                    or (len(fields) == 29 and fields[2] in (b"3", b"4", b"5"))
                ),
                "Invalid balance telemetry",
            )
            if fields[2] != b"0":
                upper = angle
            fields = fields[:-3]
        if len(fields) == 27 and fields[2] == b"0" and fields[4] == b"1":
            teach = int(fields.pop())
            require(-(2**31) <= teach < 2**31, "Invalid teaching count")
        if len(fields) == 43 and fields[26] == b"LAB":
            tick, event, requested, masked, peak, recovery, *estimates = map(
                int, fields[27:]
            )
            require(
                fields[2] == b"3"
                and 0 < tick <= 30000
                and 0 <= event < 2**31
                and abs(requested) <= 50001
                and abs(masked) <= 50001
                and 0 <= peak <= 10001
                and -1 <= recovery <= 30000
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
            fields = fields[:26]
        require(len(fields) == 26 and fields[0] == b"RUST1", "Invalid Rust report")
        tick, state, *base, disturbance, headroom, exposure, flags, ramp, off, code = (
            map(int, fields[1:])
        )
        require(
            0 <= state < len(STATES)
            and 0 <= code < len(RUST_FAULTS)
            and (state == 5) == (code != 0)
            and off == int(state in (0, 5))
            and (not base[0] or state == 0)
            and 0 <= headroom <= MAX_AXIS_MV
            and 0 <= exposure <= 1050
            and 0 <= flags < 64
            and abs(ramp) <= 60000,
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
            balance_design=design,
            learning=learning,
            tunable=tunable,
            upper_mdeg=upper,
        )
        require(
            0 <= sample.tick < 2**32
            and 0 <= sample.run < 2**32
            and 0 <= sample.rotor < 16384
            and 0 <= sample.warnings < 1024
            and -(2**31) <= disturbance < 2**31
            and 1 <= sample.qe <= 250
            and 1 <= sample.de <= 250
            and sample.ready in (0, 1)
            and sample.checked in (0, 1)
            and (code or (1372 <= sample.bus <= 1698 and 0 < sample.work < 7728)),
            "Invalid Rust feedback",
        )
        return sample
