"""Read the paired Rust bench's rotor count only while idle with gates off."""

import json
import time
from collections.abc import Iterator

import serial

from robot.dashboard import motor, motor_schema
from robot.rust_report import Sample


def connect() -> serial.Serial:
    return motor.connect(motor_schema.load()["telemetry"])


def lines(source: serial.Serial) -> Iterator[bytes]:
    """One outstanding READ at a time. Never issue a motor or lease command."""
    period = 1 / motor_schema.load()["telemetry"]["poll_hz"]
    previous = None
    while True:
        if source.write(b"READ\n") != 5:
            raise OSError("Incomplete USB request")
        data = source.read_until(size=512)
        try:
            if not data.endswith(b"\n"):
                raise ValueError("Incomplete encoder report")
            sample = Sample.parse(data)
            if sample.state == "fault":
                raise ValueError(f"Controller fault · {sample.fault}")
            if sample.state != "idle" or not sample.gate_off:
                raise ValueError("Idle with gates off required")
            if (
                previous is not None
                and not 0 < (sample.tick - previous) % 2**32 < 2**31
            ):
                raise ValueError("Stale encoder report")
        except ValueError as exc:
            yield json.dumps({"error": str(exc)}).encode() + b"\n"
            return
        previous = sample.tick
        yield (
            json.dumps(
                {"rotor": sample.rotor, "tick": sample.tick, "bus": sample.bus}
            ).encode()
            + b"\n"
        )
        time.sleep(period)
