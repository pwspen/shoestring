"""Read only the gate-off diagnostic stream from the bench XDrive on Home."""

import re
from collections.abc import Iterator

import serial
from serial.tools import list_ports

STM32_CDC = (0x0483, 0x5740)
ODRIVE = (0x1209, 0x0D32)
DFU = (0x0483, 0xDF11)
REPORT = re.compile(
    rb"(?:BENCH )?GATE_OFF frame=0x[\da-fA-F]{1,6} status=[A-Z_]+"
    rb"(?: deg=\d+(?:\.\d+)?)? good=\d+ invalid=\d+ magnetic=\d+\r?\n"
    rb"|GATE_OFF i2c=0x[04]6 status=[A-Z_]+"
    rb"(?: deg=\d+(?:\.\d+)?)? good=\d+ invalid=\d+\r?\n"
    rb"|GATE_OFF csn=(?:HIGH|LOW) remaining=(?:[1-9]\d{0,2}|[1-4]\d{3}|5000) pin=[01]\r?\n"
    rb"|GATE_OFF intervals=1000 us=[1-9]\d{0,9} gap=[1-9]\d{0,9} read=[1-9]\d{0,9}"
    rb"(?: spi=(?:2625000|5250000) target=(?:1000|5000|20000)"
    rb" work=[1-9]\d{0,9} overruns=\d{1,10})?\r?\n"
)


def port() -> str:
    """Never probe arbitrary ports, including the arms and depth camera."""
    devices = {(p.device, (p.vid, p.pid)) for p in list_ports.comports()}
    candidates = [name for name, ids in devices if ids == STM32_CDC]
    if len(candidates) == 1:
        return candidates[0]
    if candidates:
        raise ValueError(
            "Several STM32 boards detected. Leave only the XDrive connected."
        )
    if any(ids == ODRIVE for _, ids in devices):
        raise ValueError(
            "ODrive USB detected. The external MT6701 needs the encoder firmware."
        )
    if any(ids == DFU for _, ids in devices):
        raise ValueError("STM32 in DFU mode. Reset into the encoder firmware.")
    raise ValueError(
        "No XDrive detected on the server. Check board power and USB data."
    )


def connect() -> serial.Serial:
    return serial.Serial(port(), 115200, timeout=0.5, exclusive=True)


def lines(source: serial.Serial) -> Iterator[bytes]:
    """Keep the HTTP stream responsive even if the board goes silent."""
    pending = b""
    while True:
        chunk = source.read_until(size=256)
        pending += chunk
        if pending.endswith(b"\n"):
            yield pending if REPORT.fullmatch(pending) else b"\n"
            pending = b""
        else:
            if len(pending) > 256:
                pending = b""
            yield b"\n"
