"""Read the Sipeed MaixSense A010 ToF camera over its USB serial port.

The module is a BL702 behind an FTDI bridge: it takes AT commands and streams
8-bit depth frames on the same port (see a010.md and
hardware/datasheets/sipeed-maixsense-a010-datasheet-rev1.0.pdf). `Parser`
turns the byte stream into `Frame`s; `Feed` owns the port and a reader thread
and hands the latest frame to whoever waits for it.
"""

from __future__ import annotations

import base64
import json
import struct
import threading
import time
from collections import deque
from collections.abc import Callable, Iterator
from contextlib import contextmanager, suppress
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Protocol

HEADER = b"\x00\xff"
TAILS = (0xDD, 0xCC)
INFO = 16  # bytes between the length and the pixels
MAX_FPS = 19  # AT+FPS takes 1..19
MAX_SIDE = 100
BAUD = 921600
COMMAND_PAUSE = 0.1  # s the firmware needs between AT commands
RANGE_MM = 2500  # the far end of the sensor's range, where UNIT=0 saturates
FTDI_VID = 0x0403
PORTS_FILE = Path(__file__).resolve().parents[3] / "ports.json"  # the arms'
Units = range(10)  # AT+UNIT: 0 is the square-root auto scale, 1..9 mm per step


def depth_mm(pixel: int, unit: int) -> float:
    """Distance a pixel value stands for. With UNIT=0 the device quantizes
    16-bit depth as 5.1*sqrt(mm), finer close up; otherwise `unit` mm per step."""
    return pixel * unit if unit else (pixel / 5.1) ** 2


@dataclass(frozen=True)
class Frame:
    id: int
    rows: int
    cols: int
    pixels: bytes  # row-major, one byte each; 0 is no return

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "rows": self.rows,
            "cols": self.cols,
            "pixels": base64.b64encode(self.pixels).decode(),
        }


def encode(frame: Frame, tail: int = TAILS[0]) -> bytes:
    """The packet the device sends for `frame`; the inverse of `Parser`."""
    info = bytearray(INFO)
    info[10], info[11] = frame.rows, frame.cols
    info[12:14] = struct.pack("<H", frame.id)
    body = HEADER + struct.pack("<H", INFO + len(frame.pixels)) + bytes(info)
    body += frame.pixels
    return body + bytes([sum(body) & 0xFF, tail])


class Parser:
    """Cuts frames out of the serial stream: `00 FF`, little-endian length of
    the rest before the checksum, 16 info bytes (rows at 14, cols at 15, frame
    id at 16..17 from the packet start), the pixels, a sum checksum and `DD`.
    Repeated frame ids and anything that fails the checks are dropped."""

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.last_id: int | None = None

    def feed(self, data: bytes) -> list[Frame]:
        self.buffer += data
        frames = []
        while True:
            start = self.buffer.find(HEADER)
            if start < 0:
                # Keep the possible first half of a header.
                del self.buffer[:-1]
                break
            del self.buffer[:start]
            if len(self.buffer) < 4:
                break
            (length,) = struct.unpack_from("<H", self.buffer, 2)
            total = 4 + length + 2
            if length > INFO + MAX_SIDE * MAX_SIDE:
                del self.buffer[:1]
                continue
            if len(self.buffer) < total:
                break
            packet = bytes(self.buffer[:total])
            frame = self._check(packet, length)
            if frame is None:
                del self.buffer[:1]  # resync on the next header
                continue
            del self.buffer[:total]
            if frame.id != self.last_id:
                self.last_id = frame.id
                frames.append(frame)
        return frames

    @staticmethod
    def _check(packet: bytes, length: int) -> Frame | None:
        if packet[-1] not in TAILS or packet[-2] != sum(packet[:-2]) & 0xFF:
            return None
        rows, cols = packet[14], packet[15]
        if length < INFO or length - INFO != rows * cols:
            return None
        (id,) = struct.unpack_from("<H", packet, 16)
        return Frame(id, rows, cols, packet[20 : 20 + rows * cols])


class SerialPort(Protocol):
    """What `Feed` needs from pyserial's `Serial`."""

    @property
    def in_waiting(self) -> int: ...
    def read(self, size: int) -> bytes: ...
    def write(self, data: bytes) -> int | None: ...
    def close(self) -> None: ...


def open_serial(port: str) -> SerialPort:
    import serial

    return serial.Serial(port, BAUD, timeout=0.05)


def candidates(ports_file: Path = PORTS_FILE) -> list[dict[str, Any]]:
    """USB serial ports that may be the camera: the arms saved in ports.json
    are left out and the FTDI bridges, which the A010 has, come first."""
    from serial.tools import list_ports

    arms: set[str] = set()
    if ports_file.exists():
        arms = set(json.loads(ports_file.read_text()).values())
    found = [
        {
            "device": p.device,
            "description": p.description,
            "serial": p.serial_number,
            "likely": p.vid == FTDI_VID,
        }
        for p in list_ports.comports()
        if p.vid is not None and p.serial_number not in arms
    ]
    return sorted(found, key=lambda p: (not p["likely"], p["device"]))


class Feed:
    """One camera: `watch` opens its port for as long as someone looks and
    `wait` hands out each new frame. The device is told to send over USB only
    (the LCD and USB together can't keep up) at `MAX_FPS`; stopping gives the
    LCD back."""

    def __init__(self, open: Callable[[str], SerialPort] = open_serial) -> None:
        self.open = open
        self.port: str | None = None
        self.unit = 0
        self.error: str | None = None
        self.frames = 0
        self._serial: SerialPort | None = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._lock = threading.RLock()  # start, stop and commands
        self._new = threading.Condition()
        self._frame: Frame | None = None
        self._seq = 0
        self._watchers = 0
        self._times: deque[float] = deque(maxlen=2 * MAX_FPS)

    @contextmanager
    def watch(self, port: str, unit: int | None = None) -> Iterator[None]:
        """Keep `port` open while the block runs; the last watcher closes it."""
        with self._new:
            self._watchers += 1
        try:
            self.start(port, unit)
            yield
        finally:
            with self._new:
                self._watchers -= 1
                last = self._watchers == 0
            if last:
                self.stop()

    def start(self, port: str, unit: int | None = None) -> None:
        """Open `port` unless it's the one streaming; `unit` is kept if None."""
        if unit is not None and unit not in Units:
            raise ValueError(f"unit must be in {Units.start}..{Units.stop - 1}")
        with self._lock:
            if port == self.port and self._thread and self._thread.is_alive():
                if unit is not None and unit != self.unit:
                    self.set_unit(unit)
                return
            self.stop()
            if unit is not None:
                self.unit = unit
            self.port, self.error, self.frames = port, None, 0
            with self._new:
                self._times.clear()
            try:
                self._serial = self.open(port)
            except (OSError, ValueError) as error:  # pyserial's are OSErrors
                self.error = f"{port}: {error}"
                self._notify(None)
                return
            self._command("AT+DISP=2")  # USB only
            self._command("AT+BINN=1")  # full 100x100
            self._command(f"AT+UNIT={self.unit}")
            self._command(f"AT+FPS={MAX_FPS}")
            self._stop.clear()
            self._thread = threading.Thread(target=self._read, daemon=True)
            self._thread.start()

    def stop(self) -> None:
        with self._lock:
            thread, self._thread = self._thread, None
            if thread:
                self._stop.set()
                thread.join(timeout=2)
            if self._serial:
                with suppress(OSError):  # unplugged already
                    self._command("AT+DISP=1")  # the LCD again
                    self._serial.close()
                self._serial = None
            self.port = None
            self._notify(None)

    def set_unit(self, unit: int) -> None:
        if unit not in Units:
            raise ValueError(f"unit must be in {Units.start}..{Units.stop - 1}")
        with self._lock:
            self.unit = unit
            if self._serial:
                self._command(f"AT+UNIT={unit}")

    def wait(self, seen: int, timeout: float) -> tuple[int, Frame | None]:
        """Block until a frame newer than `seen` or `timeout`; returns the
        sequence number to pass next time and the frame, None on timeout or
        when the stream ends."""
        with self._new:
            self._new.wait_for(lambda: self._seq != seen, timeout)
            return self._seq, self._frame

    def status(self) -> dict[str, Any]:
        with self._new:
            times = list(self._times)
        fps = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 else 0.0
        if times and time.monotonic() - times[-1] > 1:
            fps = 0.0
        return {
            "port": self.port,
            "unit": self.unit,
            "fps": round(fps, 1),
            "frames": self.frames,
            "error": self.error,
            "max_fps": MAX_FPS,
            "range_mm": RANGE_MM,
        }

    def _command(self, command: str) -> None:
        assert self._serial
        self._serial.write(command.encode() + b"\r")
        time.sleep(COMMAND_PAUSE)

    def _read(self) -> None:
        parser = Parser()
        serial = self._serial
        assert serial
        try:
            while not self._stop.is_set():
                data = serial.read(serial.in_waiting or 1)
                if not data:
                    continue
                for frame in parser.feed(data):
                    self.frames += 1
                    with self._new:
                        self._times.append(time.monotonic())
                    self._notify(frame)
        except OSError as error:  # unplugged
            self.error = f"{self.port}: {error}"
            self._notify(None)

    def _notify(self, frame: Frame | None) -> None:
        with self._new:
            self._frame = frame
            self._seq += 1
            self._new.notify_all()
