"""Keyboard, slider and bounce controls for the simulated SO-101-driven arm."""

import os
import select
import sys
import threading
import time
from collections.abc import Callable, Iterator
from contextlib import contextmanager

from robot.robots import hand_demo
from robot.robots.robot import Robot

KEYS = {
    "shoulder_pan": "jl",
    "shoulder_lift": "ki",
    "elbow_flex": "hu",
    "wrist_flex": "yo",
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
        raise ValueError("Keyboard and bounce speed must be between 0 and 1")
    return float(value)


def validate_angles(angles: object) -> dict[str, float]:
    if not isinstance(angles, dict):
        raise TypeError("Expected joint angles")
    for name, value in angles.items():
        if (
            name not in KEYS
            or type(value) not in (float, int)
            or not -360 <= value <= 360
        ):
            raise ValueError("Invalid joint angle")
    return angles


def validate_bounce(bounce: object) -> dict[str, bool]:
    if not isinstance(bounce, dict) or any(
        name not in KEYS or not isinstance(enabled, bool)
        for name, enabled in bounce.items()
    ):
        raise ValueError("Invalid joint bounce settings")
    return bounce


def validate_demo(value: object) -> bool | None:
    if value is not None and not isinstance(value, bool):
        raise ValueError("Invalid hand demo setting")
    return value


class Manual:
    def __init__(self, robot: Robot):
        self._lock = threading.Lock()
        # Direction and accumulated seconds at full speed for each sweep.
        self._bounce: dict[str, tuple[int, float]] = {}
        self.bouncing: list[str] = []
        self._demo: hand_demo.HandDemo | None = None
        self.demo_phase: str | None = None
        self.ranges = {j.name: j.range for j in robot.joints if j.name in KEYS}
        self.goal = {j.name + ".pos": j.centre for j in robot.joints}
        self._command = self.goal
        self._values = dict.fromkeys(self.ranges, 0.0)
        self._seconds = dict.fromkeys(self.ranges, 0.0)
        self._angles: dict[str, float] = {}
        self._held = ""
        self._until = {}
        self._speed = 1.0
        self._last = time.monotonic()

    def _accrue(self, now: float) -> None:
        """Split elapsed time at input changes, including taps between ticks."""
        for name, (minus, plus) in KEYS.items():
            if name not in self.ranges:
                continue
            for key, sign in ((minus, -1), (plus, 1)):
                end = min(now, self._until.get(key, self._last))
                self._seconds[name] += sign * self._speed * max(0, end - self._last)
        elapsed = self._speed * (now - self._last)
        for name, (direction, seconds) in self._bounce.items():
            self._bounce[name] = direction, seconds + elapsed
        self._last = now

    def update(
        self,
        keys: str,
        *,
        pulse: bool = False,
        speed: float | None = None,
        angles: dict[str, float] | None = None,
        bounce: dict[str, bool] | None = None,
        hand_demo_enabled: bool | None = None,
    ) -> None:
        validate_keys(keys)
        validate_demo(hand_demo_enabled)
        toggles = validate_bounce(bounce if bounce is not None else {})
        requested = validate_angles(angles if angles is not None else {})
        with self._lock:
            now = time.monotonic()
            self._accrue(now)
            if speed is not None:
                self._speed = validate_speed(speed)
            if hand_demo_enabled and self._demo is None:
                self._demo = hand_demo.HandDemo(now, self._command, self.ranges)
                for name in hand_demo.JOINTS:
                    self._bounce.pop(name, None)
            elif hand_demo_enabled is False:
                self._demo = None
            for name, enabled in toggles.items():
                if enabled and name in self.ranges:
                    self._bounce.setdefault(name, (1, 0.0))
                else:
                    self._bounce.pop(name, None)
            for name, pair in KEYS.items():
                manual = name in requested or any(key in keys for key in pair)
                if name in hand_demo.JOINTS and (manual or toggles.get(name)):
                    self._demo = None
                if manual:
                    self._bounce.pop(name, None)
            self._angles.update(
                {k: v for k, v in requested.items() if k in self.ranges}
            )
            if "0" in keys:
                self._angles.clear()
                self._bounce.clear()
                self._demo = None
                self._until.clear()
                self._held = ""
                self._values = dict.fromkeys(self.ranges, 0.0)
                self._seconds = dict.fromkeys(self.ranges, 0.0)
            elif pulse:
                for key in keys:
                    if key not in self._held or self._until[key] <= now:
                        self._until[key] = now + PULSE
            else:
                for key in self._held:
                    self._until.pop(key, None)
                self._held = keys
                self._until.update(dict.fromkeys(keys, now + TIMEOUT))

    def values(self, base: dict[str, float] | None = None) -> dict[str, float]:
        from robot.robots.arm import trim_rates

        with self._lock:
            now = time.monotonic()
            self._accrue(now)
            moving = any(self._seconds.values())
            rates = trim_rates(self.goal) if self._bounce or moving else {}
            if moving:
                for name, rate in rates.items():
                    # Avoid winding up an invisible offset against a stop.
                    lo, hi = self.ranges[name]
                    current = self.goal[name + ".pos"]
                    delta = rate * self._seconds[name]
                    step = min(max(0, hi - current), max(min(0, lo - current), delta))
                    span = hi - lo
                    self._values[name] = min(
                        span, max(-span, self._values[name] + step)
                    )
                    self._seconds[name] = 0.0
            if base is not None:
                # Resolve absolute requests once against this tick's untrimmed pose.
                for name, angle in self._angles.items():
                    lo, hi = self.ranges[name]
                    self._values[name] = min(hi, max(lo, angle)) - base[name + ".pos"]
                self._angles.clear()
                self._apply(base, rates, now)
            return self._values.copy()

    def _apply(
        self, base: dict[str, float], rates: dict[str, float], now: float
    ) -> None:
        from robot.robots.arm import trim_targets

        target = base.copy()
        for name, offset in self._values.items():
            target[name + ".pos"] += offset
        # Move from the last target independently of changes to the leader pose.
        for name, (direction, seconds) in self._bounce.items():
            key = name + ".pos"
            step = rates[name] * seconds
            target[key] = self._command[key] + direction * step

        self.demo_phase = self._demo.apply(target, now) if self._demo else None
        self._command, self.goal = trim_targets(target)
        if self._demo:
            for name in hand_demo.JOINTS:
                if name not in self.ranges:
                    continue
                key = name + ".pos"
                self._values[name] = self._command[key] - base[key]
        self.bouncing = list(self._bounce)
        for name, (direction, _) in self._bounce.items():
            key = name + ".pos"
            angle = self._command[key]
            # Keep the reached trim on release. Coupled stops can shorten travel.
            self._values[name] = angle - base[key]
            lo, hi = self.ranges[name]
            end = angle >= hi if direction > 0 else angle <= lo
            if end or (target[key] - angle) * direction > 1e-8:
                direction = -direction
            self._bounce[name] = direction, 0.0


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

    from robot.robots.arm import ARM

    extra = "" if ARM.integrated else "q/e roll  w/s splay  "
    print(
        f"Arm −/+  j/l pan  k/i lift  h/u elbow  y/o flex  a/d deviation  {extra}r/f thumb  t/g pair  0 reset"
    )
    thread = threading.Thread(target=listen, daemon=True)
    try:
        tty.setcbreak(fd)
        thread.start()
        yield
    finally:
        done.set()
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        thread.join(timeout=0.2)
