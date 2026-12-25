"""Exclusive, supervised USB session for the XDrive Mini bench controller."""

import math
import os
import secrets
import threading
import time
from collections import deque
from dataclasses import asdict, replace

import serial

from robot import firmware_limits, protocol, xdrive
from robot.dashboard import (
    disturbance,
    hardware,
    motor_formula,
    motor_schema,
    recording,
)
from robot.dashboard.mechanism import Mechanism
from robot.dashboard.motor_fields import MODES
from robot.dashboard.motor_policy import TICKS_MS, TICKS_S
from robot.firmware_limits import OUTPUT_COUNTS
from robot.rust_report import Sample
from robot.xdrive import require

IMPEDANCE = MODES["impedance"].wire
REPORT_BYTES = 512  # unit: longest USB reply, board/main.rs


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
    require(values["sustained"] <= values["peak"], "sustained exceeds peak")


def settings(values, schema):
    """RUN fields within the limits.toml ceilings and the mode's own ranges."""
    validate_fields(values, motor_schema.bounds())
    require(values["goal"] == 0, "Enter the target as a formula")
    motor_schema.check_run(schema, values, list(MODES)[values["mode"]])
    return protocol.encode("run", values)


def spring(schema, values, config):
    """Stiffness and damping of an impedance run. They never go in RUN."""
    keys = ("stiffness", "damping")
    require(
        isinstance(values, dict) and values.keys() == set(keys),
        "Set stiffness and damping",
    )
    for name in keys:
        motor_schema.check(schema, name, values[name], config, "impedance")
    return {name: values[name] for name in keys}


def setpoint(profile, ms, config, schema):
    """The formula's value now, as a rest angle or as current on the spring."""
    value = profile.at(ms)
    target = {
        "angle": value if profile.angular else 0,
        "bias": 0 if profile.angular else value,
        "velocity": 0,
        "stiffness": config["stiffness"],
        "damping": config["damping"],
    }
    for name in protocol.fields("set"):
        motor_schema.check(schema, name, target[name], config, "impedance")
    return target


def connect(telemetry):
    """Open the paired XDrive and check it was built from these limits."""
    board = xdrive.paired()
    port = serial.Serial(
        str(board.node(xdrive.CDC)),
        115200,
        timeout=telemetry["serial_read_ms"] / 1000,
        write_timeout=telemetry["serial_write_ms"] / 1000,
        exclusive=True,
    )
    try:
        require(
            os.path.samestat(os.fstat(port.fileno()), board.node(xdrive.CDC).stat()),
            "USB changed",
        )
        port.reset_input_buffer()
        port.write(b"PROFILE\n")
        line = port.read_until(size=REPORT_BYTES)
        require(
            line.startswith(b"RUST ") and line.endswith(b"\n"),
            "Missing XDrive profile. Check firmware and USB.",
        )
        return port, firmware_limits.check_profile(line)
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
        self.samples = deque()
        self.run = None
        self.echo = None
        self.notice = ""
        self.config = None
        self.lesson = None  # the last one taken from the log
        self.live = None
        self.recorded = None  # log key that the drive's records belong to
        self.driving = None  # tick of the first drive report in this run
        self.limits_issue = None

    def _configure(self):
        # Freeze policy for the entire connection, including the gates-off pause.
        self.schema = motor_schema.load()
        # Never persist the browser lease token. Reconnecting starts a new frame.
        self.frame = secrets.token_hex()
        self.lesson = self.log.lesson if self.log else None
        self.profile = self.profile_check = self.config = None
        self.mechanism = Mechanism(self.schema["hardware"])
        self.down = None  # persistent teaching count within this encoder frame
        self.supervision = self.schema["supervision"]
        self.telemetry = self.schema["telemetry"]
        self.samples = deque(maxlen=self.telemetry["buffer_samples"])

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
        previous = command = None
        lesson = self.lesson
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
                    if self.config is not command:
                        event["command"] = command = self.config
                    if self.log:
                        event["logWarning"] = self.log.warning
                        if self.log.lesson is not lesson:
                            event["lesson"] = lesson = self.log.lesson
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
        if sample.state in ("fault", "idle", "stopping"):
            self.run = None
        elif (sample.tick - self.echo) % 2**32 >= self.supervision[
            "hold_ms"
        ] * TICKS_MS:
            self._write(self._delayed_stop())
        elif sample.state == "drive" and self.driving is None:
            self.driving = sample.tick

    def _adopt(self, schema):
        """Use what the runs so far have taught, never in the middle of one."""
        require(
            schema["revision"] == self.schema["revision"],
            "Motor settings changed. Reload the page.",
        )
        self.schema = schema
        self.mechanism.use(schema["hardware"])

    def _learned(self, sample):
        """Correct the pose with where gravity pulled during the last run."""
        lesson = self.log.lesson
        if not lesson or lesson is self.lesson or self.run is not None:
            return
        self.lesson = lesson
        if (
            sample.origin is not None
            and lesson.get("frame") == f"{self.frame}.{sample.epoch}"
        ):
            self.down = lesson["down"]
            turned = math.remainder(sample.origin - self.down, OUTPUT_COUNTS)
            self.mechanism.mark(turned * math.tau / OUTPUT_COUNTS)

    def _reference(self, sample):
        """Anchor a manual mark once, as soon as Check provides a teaching count."""
        if self.down is None and self.mechanism.marked and sample.origin is not None:
            self.down = (
                sample.origin - round(self.mechanism.shaft / math.tau * OUTPUT_COUNTS)
            ) % OUTPUT_COUNTS

    def _model(self, sample):
        """What the board gets to know about the load, all zero in the modes
        that take their current from the operator."""
        if self.config["mode"] not in disturbance.TRACKING:
            return dict.fromkeys(protocol.fields("model"), 0)
        return hardware.model(
            self.schema["hardware"], self.down if sample.origin is not None else None
        )

    def _overlay(self, sample):
        """Impedance targets come from here, so the firmware cannot report them."""
        if not (self.live and sample.run == self.run and sample.state == "drive"):
            return sample
        if self.config["mode"] != IMPEDANCE:
            return sample
        key = "angle" if self.profile.angular else "bias"
        return replace(sample, formula_target=self.live[key])

    def _delayed_stop(self):
        self.notice = "Hold signal delayed. Stop requested. Check the connection."
        self.run = None
        return "STOP"

    def _records(self, port, key):
        """Everything the drive did since the last poll. STOP stays free to
        write meanwhile. Sent for a fault too, up to its last millisecond."""
        deadline = time.monotonic() + self.supervision["session_silence_ms"] / 1000

        def read(size):
            data = b""
            while len(data) < size and time.monotonic() < deadline:
                data += port.read(size - len(data))
            require(len(data) == size, "Incomplete USB records")
            return data

        block = read(read(1)[0] * recording.layout().itemsize)
        if key:
            self.log.record(key, block)

    def _reader(self, port):
        pending = b""
        next_read = 0
        try:
            while True:
                if not pending:
                    # Polling never grants or renews a lease. Serialize writes
                    # with commands, but leave STOP free during sleep and read.
                    time.sleep(max(0, next_read - time.monotonic()))
                    with self.lock:
                        if self.port is not port:
                            return
                        # Other firmware is refused a run, so it has no records.
                        stream, key = not self.limits_issue, self.recorded
                        self._write("READ\nLOG" if stream else "READ")
                    next_read = time.monotonic() + 1 / self.telemetry["poll_hz"]
                pending += port.read_until(size=REPORT_BYTES)
                now = time.monotonic()
                with self.lock:
                    if self.port is not port:
                        return
                    require(
                        now - self.last_request
                        < self.supervision["session_idle_ms"] / 1000,
                        "Browser disconnected",
                    )
                    require(
                        now - self.received
                        < (
                            self.supervision["session_silence_ms"]
                            if self.samples
                            else self.telemetry["first_report_ms"]
                        )
                        / 1000,
                        "Missing Rust telemetry. Check firmware and USB.",
                    )
                    require(len(pending) <= REPORT_BYTES, "Oversized USB report")
                    if not pending.endswith(b"\n"):
                        continue
                    line, pending = pending, b""
                    sample = Sample.parse(line)
                    if not self.samples:
                        require(sample.state in ("idle", "fault"), "Controller is busy")
                    elif sample.state != "fault":
                        require(
                            0
                            < (sample.tick - self.samples[-1].tick) % 2**32
                            <= self.supervision["session_gap_ms"] * TICKS_MS,
                            "Controller clock reset or telemetry stalled beyond session gap",
                        )
                    self._supervise(sample)
                    sample = self._overlay(sample)
                    if (
                        sample.state == "idle"
                        and self.samples
                        and self.samples[-1].checked
                        and not sample.checked
                    ):
                        self.mechanism.marked = False
                        self.down = None
                    pose = self.mechanism.update(sample)
                    if sample.state == "idle":
                        if self.log:
                            self._learned(sample)
                        self._reference(sample)
                    sample = replace(sample, **pose)
                    if self.log:
                        if (
                            sample.restart
                            and self.samples
                            and self.samples[-1].state == "test"
                        ):
                            self.log.restart(sample, self.schema["history"]["max_runs"])
                        self.log.report(sample, self.live)
                        if self.log.current is None and key == self.recorded:
                            self.recorded = None
                    self.samples.append(sample)
                    self.received = now
                    self.lock.notify_all()
                if stream:
                    self._records(port, key)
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
                self._configure()
                require(
                    data.get("revision") == self.schema["revision"],
                    "Motor settings changed. Reload the page.",
                )
                self.port, self.limits_issue = connect(self.telemetry)
                self.token = secrets.token_urlsafe(24)
                self.recorded = None
                self.seq = 0
                self.notice = self.limits_issue or ""
                self.run = None
                self.last_request = self.received = time.monotonic()
                threading.Thread(
                    target=self._reader, args=(self.port,), daemon=True
                ).start()
                return {
                    "token": self.token,
                    "frame": self.frame,
                    "hardware": hardware.snapshot(self.schema["hardware"]),
                }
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
            if action == "upload":
                return self._upload(data)
            if action == "mark":
                return self._mark(data)
            try:
                if action != "poll":
                    command = self._command(action, data)
                    if command:
                        self._write(
                            command, "Dashboard" if action == "stop" else "Hold delayed"
                        )
                        if action == "start" and self.log:
                            logged = self.config
                            sample = self.samples[-1]
                            if sample.epoch is not None:
                                logged = logged | {
                                    "encoder_frame": f"{self.frame}.{sample.epoch}"
                                }
                                if self.down is not None:
                                    logged["marked_down"] = self.down
                            self.recorded = self.log.start(sample, logged, self.schema)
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
                    timeout=2 / self.telemetry["poll_hz"],
                )
                require(
                    self.token == data["token"] and self.seq == seq,
                    "Superseded request",
                )
                require(self.port is not None, self.error)
            return {"samples": [asdict(s) for s in self.samples]}

    def _upload(self, data):
        """Transfer with gates off. Yield to telemetry and Stop between bursts."""

        def ready():
            require(
                self.port and self.token == data["token"] and self.seq == data["seq"],
                "Upload cancelled.",
            )
            require(not self.limits_issue, self.limits_issue or "")
            require(
                self.run is None
                and self.samples
                and self.samples[-1].state == "idle"
                and self.samples[-1].ready
                and self.samples[-1].gate_off
                and time.monotonic() - self.received
                < self.supervision["silence_ms"] / 1000,
                "Wait for fresh idle telemetry with gates off.",
            )

        def breathe():
            """Release the lock until the reader stores the next report. Chunks
            fill the USB queue, so a report can take tens of milliseconds."""
            last = self.received
            self.lock.wait_for(
                lambda: self.received != last or self.port is None,
                timeout=self.supervision["silence_ms"] / 1000,
            )

        ready()
        self.profile = self.profile_check = None
        profile, _, _ = motor_formula.compile_profile(self.schema, data.get("formula"))
        require(
            data.get("identity") == profile.identity,
            "Preview changed. Review the formula again.",
        )
        try:
            # The server streams an impedance formula. Nothing goes to the board.
            for i, chunk in enumerate(() if profile.streamed else profile.chunks()):
                if i % 8 == 0:
                    breathe()
                ready()
                self._write(chunk)
            breathe()
            ready()
        except OSError as exc:
            self._close(str(exc))
            raise
        self.profile = profile
        return {"loaded": profile.identity}

    def edit_hardware(self, data):
        """Change the installed load. Every model and limit was built from it."""
        with self.lock:
            require(self.port is None, "Disconnect USB before changing hardware.")
            hardware.edit(data, motor_schema.load()["hardware"])
        return {"saved": True}

    def _mark(self, data):
        """Tell the model where the resting hardware is. Moves nothing."""
        degrees = data.get("degrees")
        require(
            type(degrees) in (int, float) and abs(degrees) <= 360,
            "Mark an angle within one turn.",
        )
        require(
            self.samples and self.samples[-1].state == "idle", "Mark it with gates off."
        )
        self.mechanism.mark(math.radians(degrees))
        self.down = None
        self._reference(self.samples[-1])
        return {}

    def _command(self, action, data):
        if action == "keep" and (
            self.run is None or data.get("run", self.run) != self.run
        ):
            return None
        if action == "stop":
            self.run = None
            self.lock.notify_all()
            return "STOP"
        if action == "start" and self.run is None:
            self._adopt(motor_schema.load())
            if self.log and self.samples:
                self._learned(self.samples[-1])
        age = time.monotonic() - self.received
        if action == "keep" and age >= self.supervision["silence_ms"] / 1000:
            return self._delayed_stop()
        require(
            self.samples and age < self.supervision["silence_ms"] / 1000,
            "No fresh telemetry",
        )
        s = self.samples[-1]
        stamp = data.get("tick")
        require(type(stamp) is int, "Invalid browser timestamp")
        echoed = next((v for v in self.samples if v.tick == stamp), None)
        fresh = (
            echoed is not None
            and (s.tick - stamp) % 2**32 <= self.supervision["echo_ms"] * TICKS_MS
        )
        if action == "keep":
            if not 0 < (stamp - self.echo) % 2**32 < 2**31:
                return None
            # Include time waiting for the next serial report. Leave room
            # for USB delivery before the MCU's 120 ms freshness deadline.
            if (
                not fresh
                or (s.tick - stamp) % 2**32 + age * TICKS_S
                >= self.supervision["feedback_age_ms"] * TICKS_MS
            ):
                return self._delayed_stop()
            require(
                echoed.run == self.run and echoed.state in ("drive", "offsets"),
                "Run was not acknowledged",
            )
            self.echo = stamp
            if (
                self.config
                and self.config["mode"] == IMPEDANCE
                and echoed.state == "drive"
            ):
                # Aim for the newest report, which the echo may trail slightly.
                ms = ((s.tick - self.driving) % 2**32) // TICKS_MS
                self.live = setpoint(self.profile, ms, self.config, self.schema)
                return f"SET {stamp} {self.run} {protocol.encode('set', self.live)}"
            return f"KEEP {stamp} {self.run}"
        require(not self.limits_issue, self.limits_issue or "")
        require(fresh, "Stale browser command. Check the connection.")
        require(
            s.ready and s.gate_off and s.state == "idle" and self.run is None,
            "Wait for the controller to be ready with gates off",
        )
        self.notice = ""
        identity = data.get("identity")
        require(
            identity is not None and self.profile and self.profile.identity == identity,
            "Load this formula with gates off first.",
        )
        prefix = "" if self.profile.streamed else f"PATH {self.profile.header} "
        if action == "test":
            self.profile_check = s.tick
            return prefix + f"TEST RUST1 {s.tick}"
        require(
            action == "start" and s.checked,
            "Complete the gate-off check",
        )
        low, high = self.schema["firmware"]["bus"]["start_adc"]
        require(
            low <= s.bus <= high,
            f"Expected a {firmware_limits.bus_volts(low)}–"
            f"{firmware_limits.bus_volts(high)} V supply (bus.start_adc)",
        )
        self.config = data.get("settings")
        config = settings(self.config, self.schema)
        learned = self._model(s)
        if self.config["mode"] == IMPEDANCE:
            self.config = self.config | spring(
                self.schema, data.get("spring"), self.config
            )
        require(
            s.formula_checked == bool(prefix) and self.profile_check == s.run,
            "Run Check for this command first.",
        )
        self.profile.check(self.config)
        self.config = self.config | learned | {"formula": self.profile.metadata}
        self.live = self.driving = None
        self.mechanism.split = disturbance.split(self.schema["hardware"], self.config)
        self.run = self.echo = s.tick
        model = protocol.encode("model", learned)
        return prefix + f"RUN RUST1 {s.tick} {config} {model}"
