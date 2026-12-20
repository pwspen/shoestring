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
PULSE = 0.06  # seconds, renewed by terminal key repeat
TIMEOUT = 0.36  # three missed browser heartbeats


def validate_keys(keys: object) -> str:
    if (
        not isinstance(keys, str)
        or len(keys) > len(ALLOWED)
        or any(k not in ALLOWED for k in keys)
    ):
        raise ValueError("Invalid arm keys")
    return keys


def validate_speed(value: object) -> float:
    if type(value) not in (int, float) or not 0 <= value <= 1:
        raise ValueError("Keyboard speed must be between 0 and 1")
    return float(value)


class Manual:
    def __init__(self, robot: Robot):
        self._lock = threading.Lock()
        self._ranges = {j.name: j.range for j in robot.joints if j.name in KEYS}
        self.goal = {j.name + ".pos": j.centre for j in robot.joints}
        self._values = dict.fromkeys(KEYS, 0.0)
        self._seconds = dict.fromkeys(KEYS, 0.0)
        self._held = ""
        self._until = {}
        self._speed = 1.0
        self._last = time.monotonic()

    def _accrue(self, now: float) -> None:
        """Split elapsed time at input changes, including taps between ticks."""
        for name, (minus, plus) in KEYS.items():
            for key, sign in ((minus, -1), (plus, 1)):
                end = min(now, self._until.get(key, self._last))
                self._seconds[name] += sign * self._speed * max(0, end - self._last)
        self._last = now

    def update(
        self, keys: str, *, pulse: bool = False, speed: float | None = None
    ) -> None:
        validate_keys(keys)
        with self._lock:
            now = time.monotonic()
            self._accrue(now)
            if speed is not None:
                self._speed = validate_speed(speed)
            if "0" in keys:
                self._until.clear()
                self._held = ""
                self._values = dict.fromkeys(KEYS, 0.0)
                self._seconds = dict.fromkeys(KEYS, 0.0)
            elif pulse:
                for key in keys:
                    if key not in self._held or self._until[key] <= now:
                        self._until[key] = now + PULSE
            else:
                for key in self._held:
                    self._until.pop(key, None)
                self._held = keys
                self._until.update(dict.fromkeys(keys, now + TIMEOUT))

    def values(self) -> dict[str, float]:
        from robot.robots.arm import trim_rates

        with self._lock:
            self._accrue(time.monotonic())
            if any(self._seconds.values()):
                for name, rate in trim_rates(self.goal).items():
                    # Avoid winding up an invisible offset against a stop.
                    lo, hi = self._ranges[name]
                    current = self.goal[name + ".pos"]
                    delta = rate * self._seconds[name]
                    step = min(max(0, hi - current), max(min(0, lo - current), delta))
                    span = hi - lo
                    self._values[name] = min(
                        span, max(-span, self._values[name] + step)
                    )
                    self._seconds[name] = 0.0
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
