"""Exclusive, supervised USB session for the XDrive Mini bench controller."""

import os
import secrets
import threading
import time
from collections import deque
from dataclasses import asdict, replace

import serial

from robot import rust_build, xdrive
from robot.dashboard.motor_trace import TraceReader
from robot.servo_report import RUST, Sample
from robot.xdrive import require

# Wire units are integers. The MCU enforces these bounds independently.
BOUNDS = {
    "mode": (0, 2),
    "goal": (-60000, 60000),
    "ma": (50, 7000),
    "mrpm": (100, 60000),
    "mv": (100, 3000),
    "ms": (0, 3600000),
    "cp": (100, 800),
    "ci": (0, 1500),
    "vp": (10, 500),
    "vi": (0, 2000),
    "vd": (0, 200),
    "pp": (1, 15),
}
RUN_BOUNDS = {
    **BOUNDS,
    "goal": (-359999, 359999),
    "mv": (100, 5560),
    "md": (100, 5560),
    "qe": (1, 250),
    "de": (1, 250),
    "travel": (100, 360000),
    "accel": (100, 60000),
}
SERVO4_BOUNDS = {**RUN_BOUNDS, "vp": (10, 10000)}
MOTION_PID = ("vp", "vi", "vd", "pp")
LADRC_BOUNDS = {"response": (100, 2000), "observer": (2, 50)}
SERVO6_BOUNDS = {
    **{k: v for k, v in RUN_BOUNDS.items() if k not in MOTION_PID},
    **LADRC_BOUNDS,
    "b0": (0, 100000),
}
VERSIONS = {
    2: BOUNDS,
    3: RUN_BOUNDS,
    4: SERVO4_BOUNDS,
    5: SERVO4_BOUNDS,
    6: SERVO6_BOUNDS,
    7: {**SERVO6_BOUNDS, "sustain": (1, 7000)},
    RUST: {**SERVO6_BOUNDS, "observer": (10, 10), "sustain": (1, 7000)},
}


def settings(values, version=2):
    require(version in VERSIONS, "Unsupported servo version")
    bounds = VERSIONS[version]
    require(
        isinstance(values, dict) and values.keys() == bounds.keys(),
        "Missing motor settings",
    )
    for name, (low, high) in bounds.items():
        v = values[name]
        require(
            type(v) is int and low <= v <= high, f"Outside allowed range for {name}"
        )
    if version >= 7:
        require(
            values["sustain"] <= values["ma"], "Sustained current exceeds peak limit"
        )
    if version >= 6:
        if values["mode"]:
            require(values["b0"] >= 10, "Enter acceleration per amp for LADRC")
            minimum = 1858 if values["mode"] == 2 else 1246
            require(
                values["response"] * values["observer"] >= minimum,
                "Increase observer bandwidth or response time",
            )
        else:
            require(values["b0"] == 0, "Torque mode bypasses LADRC")
    require(values["ms"] == 0 or values["ms"] >= 100, "Use 0 or at least 100 ms")
    travel = values["travel"] - 1 if version >= 3 else 6000
    limit = (values["ma"], values["mrpm"], travel)[values["mode"]]
    require(abs(values["goal"]) <= limit, "Target exceeds the selected limit")
    return " ".join(str(values[k]) for k in bounds)


def connect():
    board = xdrive.paired()
    if (xdrive.USB / board.port / "product").read_text().strip() == rust_build.PRODUCT:
        board = replace(board, product=rust_build.PRODUCT)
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
        port.rust_bench = board.product == rust_build.PRODUCT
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
        self.trace = None
        self.run = None
        self.echo = None
        self.notice = ""

    def _close(self, reason):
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
        previous = sent_trace = None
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
                    if self.log:
                        event["logWarning"] = self.log.warning
                    if self.trace is not None and self.trace is not sent_trace:
                        sent_trace = self.trace
                        event["trace"] = sent_trace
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
        if sample.state in ("idle", "fault", "stopping"):
            self.run = None
        elif (sample.tick - self.echo) % 2**32 >= 3200:
            # Stop at 160 ms so a slow browser needn't latch the MCU's 200 ms fault.
            self._write(self._delayed_stop())

    def _delayed_stop(self):
        self.notice = "Hold signal delayed. Stop requested. Check the connection."
        self.run = None
        return "STOP"

    def _reader(self, port):
        marker = False
        trace = TraceReader()
        recorder = False
        pending = b""
        rust = port.rust_bench is True
        next_read = 0
        try:
            while True:
                if rust and not pending:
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
                        "Missing servo telemetry. Check firmware and USB.",
                    )
                    require(len(pending) <= 256, "Oversized USB report")
                    if not pending.endswith(b"\n"):
                        continue
                    line, pending = pending, b""
                    if rust:
                        require(line.startswith(b"RUST1 "), "Unexpected Rust reply")
                    if marker and line.strip() == b"TRACE4 READY":
                        recorder = True
                        continue
                    if line.startswith(b"TRACE4 "):
                        result = trace.feed(
                            line, self.samples[-1] if self.samples else None
                        )
                        if result is not None:
                            self.trace = result
                        continue
                    if line.startswith(xdrive.MARKER):
                        require(
                            line.strip() == xdrive.MARKER + b"servo",
                            "Install the servo image before connecting.",
                        )
                        marker = True
                    if line.startswith(b"SERVO1 "):
                        raise ValueError(
                            "Older servo firmware. Install SERVO3 before connecting."
                        )
                    if not rust and not line.startswith(
                        (
                            b"SERVO2 ",
                            b"SERVO3 ",
                            b"SERVO4 ",
                            b"SERVO5 ",
                            b"SERVO6 ",
                            b"SERVO7 ",
                        )
                    ):
                        continue
                    sample = Sample.parse(line)
                    require(
                        not self.samples or self.samples[-1].version == sample.version,
                        "Servo version changed during session",
                    )
                    if not self.samples:
                        if not (marker or sample.gate_off):
                            continue
                        require(sample.state in ("idle", "fault"), "Controller is busy")
                    elif sample.state != "fault":
                        require(
                            0 < (sample.tick - self.samples[-1].tick) % 2**32 <= 4000,
                            "Controller clock reset or telemetry stalled for over 200 ms",
                        )
                    sample = (
                        replace(
                            sample,
                            gate_off=True,
                            recorder=recorder and sample.version == 4,
                        )
                        if marker and sample.state in ("idle", "fault")
                        else sample
                    )
                    marker = False
                    if not sample.gate_off or (
                        self.trace and sample.run != self.trace["run"]
                    ):
                        self.trace = None
                    self._supervise(sample)
                    if self.log:
                        self.log.report(sample)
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
                self.trace = None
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
                            self.log.start(self.samples[-1], data["settings"])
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
            self.run = None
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
            require(
                echoed.run == self.run and echoed.state in ("drive", "offsets"),
                "Run was not acknowledged",
            )
            self.echo = stamp
            return f"KEEP {stamp} {self.run}"
        require(fresh, "Stale browser command. Check the connection.")
        require(
            s.ready and s.state == "idle" and self.run is None,
            "Wait for a stationary shaft",
        )
        self.notice = ""
        # Discard a partial line only while idle. A delayed delimiter in
        # an active run would itself be a firmware command fault.
        tag = "RUST1" if s.version == RUST else f"SERVO{s.version}"
        prefix = "" if s.version == RUST else "!\n"
        if action == "test":
            return f"{prefix}TEST {tag} {s.tick}"
        require(
            action == "start" and s.checked,
            "Complete the gate-off check",
        )
        require(23 <= s.bus * 3.3 * 19 / 4095 <= 25, "Expected 24 V supply")
        config = settings(data.get("settings"), s.version)
        self.run = self.echo = s.tick
        return f"{prefix}RUN {tag} {s.tick} {config}"
