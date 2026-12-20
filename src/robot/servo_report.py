"""Decode XDrive telemetry for the dashboard and Linux updater."""

from dataclasses import dataclass

from robot.xdrive import require

STATES = ("idle", "test", "offsets", "drive", "stopping", "fault")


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
    version: int = 2
    vd_mv: int | None = None
    vq_mv: int | None = None
    qe: int = 160
    de: int = 180
    bridge_ma: int | None = None
    disturbance_mrad_s2: int | None = None
    predicted_q_ma: int | None = None
    residual_rms_ma: int | None = None
    headroom_mv: int | None = None
    exposure_permille: int | None = None
    constraints: int | None = None
    reference_mrpm: int | None = None
    block_request_ma: int | None = None
    block_q_ma: int | None = None
    block_rail_ticks: int | None = None
    gate_off: bool = False
    recorder: bool = False

    @classmethod
    def parse(cls, line):
        tag, tick, state, *values, reason = line.decode("ascii").split()
        require(
            (tag, len(values))
            in (
                ("SERVO2", 12),
                ("SERVO3", 16),
                ("SERVO4", 17),
                ("SERVO5", 17),
                ("SERVO6", 18),
                ("SERVO7", 27),
            )
            and 0 <= int(state) < len(STATES),
            "Invalid servo report",
        )
        s = cls(
            int(tick),
            STATES[int(state)],
            *map(int, values[:12]),
            reason,
            int(tag[-1]),
            *map(int, values[12:]),
        )
        require(
            0 <= s.tick < 2**32
            and 0 <= s.run < 2**32
            and 0 <= s.rotor < 16384
            and 0
            <= s.warnings
            < (1024 if s.version >= 5 else 128 if s.version >= 3 else 64)
            and (s.bridge_ma is None or abs(s.bridge_ma) <= 7000)
            and (
                s.disturbance_mrad_s2 is None
                or -(2**31) <= s.disturbance_mrad_s2 < 2**31
            )
            and 1 <= s.qe <= 250
            and 1 <= s.de <= 250
            and s.ready in (0, 1)
            and s.checked in (0, 1)
            and (
                s.state == "fault"
                or (s.fault == "OK" and 1372 <= s.bus <= 1698 and 0 < s.work < 7728)
            ),
            "Invalid servo feedback",
        )
        if s.version == 7:
            require(
                abs(s.predicted_q_ma) <= 50000
                and 0 <= s.residual_rms_ma <= 60000
                and 0 <= s.headroom_mv <= 5560
                and 0 <= s.exposure_permille <= 1049
                and 0 <= s.constraints < 64
                and abs(s.reference_mrpm) <= 60000
                and abs(s.block_request_ma) <= 7000
                and abs(s.block_q_ma) <= 7000
                and 0 <= s.block_rail_ticks <= 200
                and (
                    (s.fault == "Q_RESPONSE" and abs(s.block_request_ma) >= 250)
                    or (
                        s.fault != "Q_RESPONSE"
                        and s.block_request_ma
                        == s.block_q_ma
                        == s.block_rail_ticks
                        == 0
                    )
                ),
                "Invalid SERVO7 diagnostics",
            )
        return s
