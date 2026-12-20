"""Keyboard trims for the simulated SO-101-driven arm, in degrees."""

import os
import select
import sys
import threading
import time
from collections.abc import Callable, Iterator
from contextlib import contextmanager

from robot.robots.robot import Robot

KEYS = {
    "forearm_roll": "qe",
    "wrist_deviation": "ad",
    "splay": "ws",
    "thumb": "rf",
    "pair": "tg",
}
ALLOWED = "0" + "".join(KEYS.values())
RATE = 30.0
TIMEOUT = 0.8  # longer gaps count as a fresh press after a disconnect


def validate_keys(keys: object) -> str:
    if (
        not isinstance(keys, str)
        or len(keys) > len(ALLOWED)
        or any(k not in ALLOWED for k in keys)
    ):
        raise ValueError("Invalid arm keys")
    return keys


class Manual:
    def __init__(self, robot: Robot):
        self._lock = threading.Lock()
        self._span = {
            j.name: j.range[1] - j.range[0] for j in robot.joints if j.name in KEYS
        }
        self._values = dict.fromkeys(KEYS, 0.0)
        self._held = ""
        self._last = 0.0

    def _move(self, keys: str, step: float) -> None:
        for name, (minus, plus) in KEYS.items():
            delta = step * ((plus in keys) - (minus in keys))
            span = self._span[name]
            self._values[name] = min(span, max(-span, self._values[name] + delta))

    def update(self, keys: str, *, pulse: bool = False) -> None:
        """Browser sends held keys. A terminal only reports individual presses."""
        validate_keys(keys)
        with self._lock:
            now = time.monotonic()
            if "0" in keys:
                self._held = ""
                self._values = dict.fromkeys(KEYS, 0.0)
            elif pulse:
                self._move(keys, 1.0)
            else:
                # Only sweep for intervals confirmed by two held-key reports.
                # A late keyup or lost connection can never extend a tap.
                elapsed = now - self._last
                if elapsed > TIMEOUT:
                    self._held = ""
                self._move("".join(k for k in keys if k not in self._held), 1.0)
                self._move("".join(k for k in keys if k in self._held), RATE * elapsed)
                self._held = keys
                self._last = now

    def values(self) -> dict[str, float]:
        with self._lock:
            return self._values.copy()


@contextmanager
def terminal(press: Callable[[str], None]) -> Iterator[None]:
    """Read one character at a time, keeping Ctrl+C and restoring the tty."""
    if not sys.stdin.isatty() or os.name != "posix":
        yield
        return
    import termios
    import tty

    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    done = threading.Event()

    def listen():
        while not done.is_set():
            if select.select([fd], [], [], 0.1)[0]:
                data = os.read(fd, 64)
                if not data:
                    return
                for key in data.decode(errors="ignore"):
                    if key in ALLOWED:
                        press(key)

    print("Arm −/+  q/e roll  a/d deviation  w/s splay  r/f thumb  t/g pair  0 reset")
    thread = threading.Thread(target=listen, daemon=True)
    try:
        tty.setcbreak(fd)
        thread.start()
        yield
    finally:
        done.set()
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        thread.join(timeout=0.2)
