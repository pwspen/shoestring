"""Exclusive, supervised USB session for the XDrive Mini bench controller."""

import os
import secrets
import threading
import time
from collections import deque
from dataclasses import asdict, replace

import serial

from robot import rust_build, xdrive
from robot.dashboard.gravity import Sweep
from robot.rust_report import MAX_AXIS_MV, Sample
from robot.xdrive import require

# Wire units are integers. The MCU enforces these bounds independently.
BOUNDS = {
    "mode": (0, 4),
    "goal": (-359999, 359999),
    "ma": (50, 7000),
    "mrpm": (100, 60000),
    "mv": (100, MAX_AXIS_MV),
    "ms": (0, 3600000),
    "cp": (10, 100000),
    "ci": (0, 10000),
    "md": (100, MAX_AXIS_MV),
    "qe": (1, 250),
    "de": (1, 250),
    "travel": (100, 360000),
    "accel": (100, 60000),
    "response": (100, 2000),
    "observer": (10, 10),
    "b0": (0, 100000),
    "sustain": (1, 7000),
}


def validate_fields(values, bounds):
    require(
        isinstance(values, dict) and values.keys() == bounds.keys(),
        "Missing motor settings",
    )
    for name, (low, high) in bounds.items():
        v = values[name]
        require(
            type(v) is int and low <= v <= high, f"Outside allowed range for {name}"
        )
    require(values["sustain"] <= values["ma"], "Sustained current exceeds peak limit")
    if values["mode"] in (1, 2):
        minimum = 1858 if values["mode"] == 2 else 1246
        require(
            values["response"] * values["observer"] >= minimum,
            "Increase response time",
        )


def settings(values):
    validate_fields(values, BOUNDS)
    if values["mode"] in (1, 2):
        require(values["b0"] >= 10, "Enter acceleration per amp for LADRC")
    else:
        require(values["b0"] == 0, "This mode bypasses LADRC")
    require(values["ms"] == 0 or values["ms"] >= 100, "Use 0 or at least 100 ms")
    if values["mode"] == 4:
        require(
            values["ma"] == 200
            and values["sustain"] <= 100
            and values["mrpm"] <= 3000
            and values["cp"] <= 1000
            and values["ci"] <= 2000
            and max(values["mv"], values["md"]) <= 1000
            and not values["ms"],
            "Probe limits exceeded",
        )
    travel = values["travel"] - 1
    limit = (values["ma"], values["mrpm"], travel, 0, 0)[values["mode"]]
    require(abs(values["goal"]) <= limit, "Target exceeds the selected limit")
    return " ".join(str(values[k]) for k in BOUNDS)


def setpoint(values, limits):
    bounds = {
        "angle": limits["travel"] - 1,
        "velocity": limits["mrpm"],
        "stiffness": 20000,
        "damping": 2000,
        "feed": limits["ma"],
    }
    validate = isinstance(values, dict) and values.keys() == bounds.keys()
    require(validate, "Expected a complete stream update")
    for name, high in bounds.items():
        low = 0 if name in ("stiffness", "damping") else -high
        require(
            type(values[name]) is int and low <= values[name] <= high,
            f"Invalid stream {name}",
        )
    return " ".join(str(values[k]) for k in bounds)


def connect():
    board = replace(xdrive.paired(), product=rust_build.PRODUCT)
    port = serial.Serial(
        str(board.node(xdrive.CDC)),
        115200,
        timeout=0.08,
        write_timeout=0.03,
        exclusive=True,
    )
    try:
        require(
            os.path.samestat(os.fstat(port.fileno()), board.node(xdrive.CDC).stat()),
            "USB changed",
        )
        port.reset_input_buffer()
        return port
    except Exception:
        port.close()
        raise


class Motor:
    """A browser must echo a recent device tick. Polling never feeds the watchdog."""

    def __init__(self, log=None):
        self.log = log
        self.lock = threading.Condition()
        self.port = None
        self.token = None
        self.error = "Connect to the paired controller."
        self.samples = deque(maxlen=20)
        self.run = None
        self.echo = None
        self.notice = ""
        self.config = None
        self.live = None
        self.capture = None
        self.sweep = None

    def _close(self, reason):
        self.sweep = None
        port, self.port = self.port, None
        self.error = reason
        pending_run = self.run is not None
        self.run = None
        self.lock.notify_all()
        if port:
            try:
                if pending_run or (
                    self.samples
                    and self.samples[-1].state in ("drive", "offsets", "test")
                ):
                    port.write(b"STOP\n")
                    if self.log:
                        self.log.stop("Disconnect")
            finally:
                if self.log:
                    self.log.finish()
                port.close()

    def close(self, token=None):
        with self.lock:
            if self.port is not None and (token is None or token == self.token):
                self._close("Disconnected")

    def stream(self, token):
        """Deliver only new reports. Never renew a run on the browser's behalf."""
        previous = None
        while True:
            with self.lock:
                self.lock.wait_for(
                    lambda previous=previous: (
                        self.port is None
                        or token != self.token
                        or (self.samples and self.samples[-1] is not previous)
                    )
                )
                if token != self.token:
                    return
                if self.port is None:
                    event = {"error": self.error}
                else:
                    self.last_request = time.monotonic()
                    batch = []
                    for sample in reversed(self.samples):
                        if sample is previous:
                            break
                        batch.append(asdict(sample))
                    previous = self.samples[-1]
                    event = {"samples": batch[::-1], "notice": self.notice}
                    if self.sweep:
                        event["gravity"] = self.sweep.status(previous)
                    if self.log:
                        event["logWarning"] = self.log.warning
                    self.notice = ""
            yield event
            if "error" in event:
                return

    def _write(self, command, source="Hold delayed"):
        packet = (command + "\n").encode("ascii")
        require(self.port.write(packet) == len(packet), "Incomplete USB command")

        if command == "STOP" and self.log:
            self.log.stop(source)

    def _supervise(self, sample):
        if self.run is None or sample.run != self.run:
            return
        if sample.state == "fault" or (
            not self.sweep and sample.state in ("idle", "stopping")
        ):
            self.run = self.sweep = None
        elif (sample.tick - self.echo) % 2**32 >= 3200:
            # Keep the browser lease through the planned gates-off pause.
            self._write(self._delayed_stop())
        elif self.sweep:
            if self.sweep.sample(sample):
                self._write("STOP", "Gravity sweep")
            if self.sweep.error:
                self.run = None

    def _delayed_stop(self):
        self.sweep = None
        self.notice = "Hold signal delayed. Stop requested. Check the connection."
        self.run = None
        return "STOP"

    def _collect(self, port):
        # Only after the idle/off acknowledgement. Interleave retrieval with
        # READ so STOP and browser telemetry remain responsive throughout.
        with self.lock:
            if self.port is not port:
                return
            key, words = self.capture
        for _ in range(4):
            with self.lock:
                if self.port is not port:
                    return
                self._write(f"TRACE {len(words) // 32}")
            line = port.read_until(size=384)
            require(line.endswith(b"\n"), "Incomplete probe block")
            if line == b"\n":
                with self.lock:
                    if self.port is port:
                        self.capture = None
                        self.notice = "Probe incomplete. No fit."
                return
            chunk = list(map(int, line.split()))
            require(
                len(chunk) == 32 and all(0 <= x < 2**32 for x in chunk),
                "Invalid probe data",
            )
            words.extend(chunk)
        if len(words) == 4096:
            self.log.capture(key, words)
            with self.lock:
                if self.port is port:
                    self.capture = None
                    self.notice = "Probe saved. Open Recent runs for the fit."

    def _reader(self, port):
        pending = b""
        next_read = 0
        try:
            while True:
                if not pending:
                    if self.capture:
                        self._collect(port)
                    # Polling never grants or renews a lease. Serialize writes
                    # with commands, but leave STOP free during sleep and read.
                    time.sleep(max(0, next_read - time.monotonic()))
                    with self.lock:
                        if self.port is not port:
                            return
                        self._write("READ")
                    next_read = time.monotonic() + 0.02
                pending += port.read_until(size=256)
                now = time.monotonic()
                with self.lock:
                    if self.port is not port:
                        return
                    require(now - self.last_request < 2, "Browser disconnected")
                    require(
                        now - self.received < (0.25 if self.samples else 1.2),
                        "Missing Rust telemetry. Check firmware and USB.",
                    )
                    require(len(pending) <= 256, "Oversized USB report")
                    if not pending.endswith(b"\n"):
                        continue
                    line, pending = pending, b""
                    sample = Sample.parse(line)
                    if not self.samples:
                        require(sample.state in ("idle", "fault"), "Controller is busy")
                    elif sample.state != "fault":
                        require(
                            0 < (sample.tick - self.samples[-1].tick) % 2**32 <= 4000,
                            "Controller clock reset or telemetry stalled for over 200 ms",
                        )
                    self._supervise(sample)
                    if self.log:
                        recording = self.log.current
                        if (
                            recording
                            and recording["run"] == sample.run
                            and recording["settings"]["mode"] == 4
                            and sample.state == "idle"
                            and sample.gate_off
                        ):
                            self.capture = (recording["id"], [])
                        self.log.report(sample, self.live)
                    self.samples.append(sample)
                    self.received = now
                    self.lock.notify_all()
        except (OSError, ValueError, TypeError) as exc:
            with self.lock:
                if self.port is port:
                    self._close(str(exc) or "USB connection failed")

    def request(self, data):
        require(isinstance(data, dict), "Expected motor request")
        with self.lock:
            action = data.get("action")
            if action == "connect":
                require(self.port is None, "Motor already in use")
                self.port = connect()
                self.token = secrets.token_urlsafe(24)
                self.samples.clear()
                self.capture = None
                self.seq = 0
                self.notice = ""
                self.run = None
                self.last_request = self.received = time.monotonic()
                threading.Thread(
                    target=self._reader, args=(self.port,), daemon=True
                ).start()
                return {"token": self.token}
            require(
                self.token and data.get("token") == self.token, "Invalid motor session"
            )
            require(self.port is not None, self.error)
            seq = data.get("seq")
            require(type(seq) is int, "Invalid request number")
            if action == "keep" and seq <= self.seq:
                return {}
            require(seq > self.seq, "Superseded request")
            self.seq = seq
            self.last_request = time.monotonic()
            if action == "disconnect":
                self._close("Disconnected")
                return {}
            try:
                if action != "poll":
                    command = self._command(action, data)
                    if command:
                        self._write(
                            command, "Dashboard" if action == "stop" else "Hold delayed"
                        )
                        if action == "start" and self.log:
                            self.log.start(self.samples[-1], self.config)
            except (OSError, ValueError) as exc:
                self._close(str(exc) or "Motor session stopped")
                raise
            if data.get("stream") is True:
                return {}
            if action == "start":
                # Include the first acknowledgement in this round trip. Waiting
                # releases the lock so the reader and STOP can proceed immediately.
                self.lock.wait_for(
                    lambda: (
                        self.token != data["token"]
                        or self.seq != seq
                        or self.run is None
                        or self.samples[-1].run == self.run
                    ),
                    timeout=0.04,
                )
                require(
                    self.token == data["token"] and self.seq == seq,
                    "Superseded request",
                )
                require(self.port is not None, self.error)
            return {"samples": [asdict(s) for s in self.samples]}

    def _command(self, action, data):
        if action == "keep" and (
            self.run is None or data.get("run", self.run) != self.run
        ):
            return None
        if action == "stop":
            self.run = self.sweep = None
            self.lock.notify_all()
            return "STOP"
        age = time.monotonic() - self.received
        if action == "keep" and age >= 0.09:
            return self._delayed_stop()
        require(self.samples and age < 0.09, "No fresh telemetry")
        s = self.samples[-1]
        stamp = data.get("tick")
        require(type(stamp) is int, "Invalid browser timestamp")
        echoed = next((v for v in self.samples if v.tick == stamp), None)
        fresh = echoed is not None and (s.tick - stamp) % 2**32 <= 1600
        if action == "keep":
            if not 0 < (stamp - self.echo) % 2**32 < 2**31:
                return None
            # Include time waiting for the next serial report. Leave room
            # for USB delivery before the MCU's 120 ms freshness deadline.
            if not fresh or (s.tick - stamp) % 2**32 + age * 20000 >= 2000:
                return self._delayed_stop()
            if self.sweep and self.sweep.waiting:
                # The motor is winding down or off. Renew only the browser hold.
                require(echoed.run == self.run, "Sweep reference lost")
                self.echo = stamp
                return None
            require(
                echoed.run == self.run and echoed.state in ("drive", "offsets"),
                "Run was not acknowledged",
            )
            self.echo = stamp
            if self.config and self.config["mode"] == 3 and echoed.state == "drive":
                target = data.get("target")
                fields = setpoint(target, self.config)
                self.live = target.copy()
                return f"SET {stamp} {self.run} {fields}"
            return f"KEEP {stamp} {self.run}"
        require(not self.capture, "Reading probe data")
        require(fresh, "Stale browser command. Check the connection.")
        continuing = action == "start" and data.get("gravity") == "up"
        require(
            s.ready and s.state == "idle" and (continuing or self.run is None),
            "Wait for a stationary shaft",
        )
        self.notice = ""
        if action == "test":
            self.sweep = None
            return f"TEST RUST1 {s.tick}"
        require(
            action == "start" and s.checked,
            "Complete the gate-off check",
        )
        require(23 <= s.bus * 3.3 * 19 / 4095 <= 25, "Expected 24 V supply")
        if continuing:
            require(
                self.sweep
                and self.run == self.sweep.run == data.get("reference")
                and self.sweep.ready(echoed)
                and (s.tick - self.echo) % 2**32 + age * 20000 < 3200,
                "No active sweep hold",
            )
            self.config = self.sweep.upright(s)
            self.sweep = None
        else:
            require(data.get("gravity") in (None, "sweep"), "Invalid gravity command")
            self.config = data.get("settings")
            self.sweep = None
            if data.get("gravity") == "sweep":
                validate_fields(self.config, BOUNDS)
                self.sweep = Sweep(s.tick, self.config, data.get("up_mrpm"))
                self.config = dict(
                    self.config, ms=min(self.config["ms"] or 120000, 120000)
                )
        config = settings(self.config)
        self.config = self.config.copy()
        self.live = None
        self.run = self.echo = s.tick
        return f"RUN RUST1 {s.tick} {config}"
