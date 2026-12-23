"""Exclusive, request-driven KB2040 bench. No motion queue or autonomous loop."""

import json
import math
import secrets
import statistics
import threading
import time
from collections import deque

import serial

from robot import kb2040 as kb

N_PER_GRAM = 0.00980665


def fit(points):
    """Least squares grams on counts. Preserve incomplete sets for later."""
    result = {"points": points}
    if len(points) < 2:
        return result
    x, y, noise = zip(*points, strict=True)
    if max(x) - min(x) <= 5 * max(1, max(noise)) or min(y) == max(y):
        return result
    slope, intercept = statistics.linear_regression(x, y)
    if (
        not slope
        or not math.isfinite(intercept / slope)
        or not math.isfinite(1 / slope)
    ):
        return result
    return {
        **result,
        "zero": -intercept / slope,
        "newtons_per_count": slope * N_PER_GRAM,
        "noise": max(noise),
    }


def load():
    return json.loads(kb.SCALE.read_text()) if kb.SCALE.exists() else {}


def save(scale):
    temp = kb.SCALE.with_suffix(".tmp")
    temp.write_text(json.dumps(scale, allow_nan=False) + "\n")
    temp.replace(kb.SCALE)


class Bench:
    def __init__(self):
        self.lock = threading.Lock()
        self.link = None
        self.token = None
        self.timer = None
        self.driving = False
        self.last = 0
        self.window = deque(maxlen=10)

    def close(self):
        with self.lock:
            self._close()

    def _close(self):
        if self.timer:
            self.timer.cancel()
        if self.link:
            if self.driving:
                try:
                    kb.command(self.link, "hold 1")
                except (OSError, ValueError):
                    pass  # The board also times out the hold independently.
                self.driving = False
            self.link.close()
        self.link = self.token = None

    def _expire(self):
        with self.lock:
            if self.link:
                remaining = self.last + 3 - time.monotonic()
                if remaining <= 0:
                    self._close()
                else:
                    self._schedule(remaining)

    def _schedule(self, delay):
        self.timer = threading.Timer(delay, self._expire)
        self.timer.daemon = True
        self.timer.start()

    def request(self, data):
        if not isinstance(data, dict) or "action" not in data:
            raise ValueError("Invalid bench request")
        action = data.get("action")
        with self.lock:
            if action == "scale":
                return {"scale": load()}
            now = time.monotonic()
            if action == "connect":
                if self.link:
                    raise ValueError("Bench in use. Close the other session first.")
                try:
                    device = kb.port()
                except SystemExit as exc:
                    raise ValueError(
                        "KB2040 Force not found. Check the server USB connection."
                    ) from exc
                self.scale = load()
                self.link = serial.Serial(
                    device, 115200, timeout=0.25, write_timeout=0.25, exclusive=True
                )
                self.token = secrets.token_urlsafe(24)
                self.window.clear()
                self.latest = None
                self.extended = False
                self.torque = None
                self.sequence = 0
                self.last = now
                self._schedule(3)
            elif (
                not self.link or data.get("token") != self.token or now - self.last > 3
            ):
                raise ValueError("Session expired. Reconnect to the bench.")
            elif action == "disconnect":
                self._close()
                return {}
            elif data.get("sequence") != self.sequence:
                raise ValueError("Out-of-order bench request")
            try:
                reply = self._exchange(action, data, now)
            except (OSError, ValueError):
                self._close()
                raise
            self.sequence += 1
            self.last = time.monotonic()
            return {"token": self.token, "sequence": self.sequence, **reply}

    def _exchange(self, action, data, now):
        rows = []

        def record(sample):
            us, raw, servo, pos, error, *extra = sample
            if servo != "1":
                return
            ticks = None if pos == "-" else int(pos)
            status = None if error == "-" else int(error)
            if not kb.valid(raw) or (
                self.latest and not 0 < us - self.latest[0] < 250000
            ):
                self.window.clear()
            if kb.valid(raw):
                self.window.append(raw)
            self.extended = bool(extra)
            load, self.torque = extra if extra else (None, None)
            self.latest = [us, raw, ticks, status, load]
            rows.append(self.latest)
            self.sample_at = time.monotonic()

        if action == "connect":
            self.link.reset_input_buffer()
            kb.command(self.link, "watch 1", record)
            kb.command(self.link, "bench 1", record)
        else:
            for _ in range(128):
                if not self.link.in_waiting:
                    break
                line = self.link.readline().decode()
                if line.startswith("S "):
                    record(kb.parse_sample(line))
            else:
                raise ValueError("Telemetry backlog. Reconnect.")
        fresh = self.latest is not None and now - self.sample_at < 0.35
        message = None
        speed = data.get("speed", 0)
        if type(speed) is not int or (speed and not 10 <= abs(speed) <= 100):
            raise ValueError("Invalid servo speed")
        moving = action == "poll" and speed != 0
        if moving and (
            not self.extended
            or not fresh
            or self.latest[3] != 0
            or self.latest[2] is None
            or now - self.last > 0.22
        ):
            moving = False
            message = "Jog paused. Check firmware and fresh servo feedback."
        if action == "off":
            report = kb.command(self.link, "off 1", record)
            self.window.clear()
            self.driving = False
            self.torque = False if report else None
            if not report:
                message = "Torque release unconfirmed. Check servo power."
        elif moving:
            verb = "renew" if self.driving else "drive"
            self.driving = True
            self.window.clear()
            report = kb.command(self.link, f"{verb} 1 {speed}", record)
            if not report:
                self.driving = False
                message = "Jog stopped. Check travel, stall, servo mode and power."
            else:
                self.torque = True
        elif self.driving:
            self.driving = False
            self.window.clear()
            if not kb.command(self.link, "hold 1", record):
                message = "Hold unconfirmed. Check servo power."
            elif action in ("add", "remove"):
                message = "Wait for the servo to stop before editing calibration."
        elif action in ("add", "remove"):
            try:
                self._calibrate(action, data, fresh)
            except ValueError as exc:
                message = str(exc)
        elif action not in ("poll", "connect"):
            raise ValueError("Unknown bench action")
        return {
            "rows": rows,
            "scale": self.scale,
            "message": message,
            "fresh": fresh,
            "ready": fresh and len(self.window) == 10,
            "torque": self.torque,
            "extended": self.extended,
        }

    def _calibrate(self, action, data, fresh):
        points = list(self.scale.get("points", []))
        if action == "add":
            grams = data.get("grams")
            if type(grams) not in (float, int) or not 0 <= grams <= 5000:
                raise ValueError("Enter 0 to 5000 grams.")
            if not fresh or len(self.window) < 10:
                raise ValueError("Wait for 10 fresh, valid samples.")
            if len(points) >= 100:
                raise ValueError("Remove a point before adding another.")
            points.append(
                [
                    statistics.median(self.window),
                    grams,
                    max(self.window) - min(self.window),
                ]
            )
        else:
            index = data.get("index")
            if type(index) is not int or not 0 <= index < len(points):
                raise ValueError("Invalid point")
            points.pop(index)
        scale = fit(points)
        save(scale)
        self.scale = scale
        self.window.clear()
