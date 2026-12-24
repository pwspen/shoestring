"""Exclusive, supervised USB session for the XDrive Mini bench controller."""

import math
import os
import secrets
import threading
import time
from collections import deque
from dataclasses import asdict

import serial

from robot import firmware_limits, protocol, xdrive
from robot.dashboard import (
    learning_settings,
    motor_experiment,
    motor_formula,
    motor_schema,
)
from robot.dashboard.gravity import Calibration, Sweep
from robot.dashboard.motor_fields import ORDINARY
from robot.dashboard.motor_motion import STEP, TURN, SnapCycle
from robot.dashboard.motor_policy import TICKS_MS, TICKS_S
from robot.firmware_limits import OUTPUT_COUNTS
from robot.rust_report import Sample
from robot.xdrive import require

# Wire mode numbers, see command.rs.
INDEXED = 5  # unit: only the completed gravity procedure starts this mode
OSCILLATE = 6  # unit: mode number
PENDULUM = (7, 8)  # unit: Double pendulum and Learn links mode numbers
LADRC = (1, 2, INDEXED, OSCILLATE)  # unit: modes with the LADRC observer
PROBE = 4  # unit: mode number
IMPEDANCE = 3  # unit: mode number
BALANCE = 7  # unit: Double pendulum mode number
TRACE_BLOCK = 32  # unit: words per TRACE reply, profile.rs
HALF_TURN = 180_000  # unit: snap phases span one output turn, in mdeg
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


def wire_settings(values, *, indexed=False, oscillate=False, balance=False):
    """Enforce the hardware ceilings from limits.toml, including derived commands."""
    bounds = motor_schema.bounds()
    if indexed:
        bounds |= {"mode": (INDEXED, INDEXED), "goal": (-HALF_TURN, HALF_TURN - 1)}
    if balance:
        bounds |= {"mode": (min(PENDULUM), max(PENDULUM))}
    if oscillate:
        bounds |= {"mode": (OSCILLATE, OSCILLATE)}
    validate_fields(values, bounds)
    if values["mode"] in LADRC:
        require(values["b0"] > 0, "Enter acceleration per amp for LADRC")
    else:
        require(values["b0"] == 0, "This mode bypasses LADRC")
    if values["mode"] == PROBE:
        level = firmware_limits.probe_level()
        require(
            values["peak"] >= level and not values["duration"],
            f"The current test needs peak of at least {level} mA and no duration",
        )
    travel = values["travel"] - 1
    limit = (values["peak"], values["speed"], travel, 0, 0, travel, travel, 0, 0)[
        values["mode"]
    ]
    require(abs(values["goal"]) <= limit, "Target exceeds the selected limit")
    return protocol.encode("run", values)


def settings(values, schema=None):
    command = wire_settings(values)
    motor_schema.check_run(
        schema or motor_schema.load(), values, ORDINARY[values["mode"]]
    )
    return command


def balance(schema, values, mark, sample):
    name = "learn" if sample.learning else "balance"
    spec = schema["modes"][name]
    rig = schema["rig"]
    require(
        rig["matches"],
        "Rig differs from the firmware design. Powered pendulum modes are blocked.",
    )
    zero = firmware_limits.load()["pendulum"]["zero_counts"]
    require(
        isinstance(mark, dict)
        and type(mark.get("zero")) is int
        and type(mark.get("run")) is int
        and -(2**31) <= mark["zero"] < 2**31
        and mark.get("run") == sample.run
        and sample.teach is not None
        and sample.gate_off
        and sample.balance_design == spec["design"]
        and abs(mark["zero"] - sample.teach) <= zero,
        "Rehearse and set the reference for this mode on matching firmware",
    )
    packet = wire_settings(values, balance=True)
    motor_schema.check_run(schema, values, name)
    require(
        all(values[k] == v for k, v in spec["fixed"].items()),
        f"Use the saved {name} drive settings",
    )
    config = values | {
        "zero": mark["zero"],
        "balance_design": spec["design"],
        **spec["assembly"],
        "rig": {k: rig[k] for k in ("values", "measured", "version")},
    }
    packet += " " + protocol.encode(
        "pendulum", {"zero": mark["zero"], "design": spec["design"]}
    )
    if sample.learning:
        require(sample.tunable, "Update the XDrive for configurable sweeps.")
        config.update(spec["values"])
        packet += " " + spec["suffix"]
    return config, packet


def oscillation(schema, values, marks, sample):
    """Derive the signed span from a single checked idle interval."""
    require(
        isinstance(marks, dict)
        and sample.teach is not None
        and sample.gate_off
        and marks.get("run") == sample.run,
        "Re-teach on compatible firmware",
    )
    a, b = marks.get("a"), marks.get("b")
    require(
        all(type(n) is int and -(2**31) <= n < 2**31 for n in (a, b)),
        "Teach both endpoints",
    )
    if abs(sample.teach - b) < abs(sample.teach - a):
        a, b = b, a
    osc = firmware_limits.load()["oscillate"]
    require(abs(sample.teach - a) <= osc["start_counts"], "Return to a taught endpoint")
    require(isinstance(values, dict) and values.get("goal") == 0, "Unexpected target")
    config = values | {"goal": round((b - a) * TURN / OUTPUT_COUNTS)}
    packet = wire_settings(config, oscillate=True)
    motor_schema.check_run(schema, config, "oscillate")
    for key in ("period", "second_period"):
        motor_schema.check(schema, key, marks.get(key), config, "oscillate")
    period = marks["period"]
    second = marks["second_period"] or period
    profile = marks.get("profile")
    require(
        profile in ("sine", "constant") and second > 0,
        "Check profile and second period",
    )
    sine = profile == "sine"
    t = min(period, second) / 1000
    distance = abs(config["goal"]) / 6  # milli-rpm seconds
    require(config["goal"] != 0, "Teach two different endpoints")
    speed = distance * (math.pi if sine else 4) / t
    accel = distance * (2 * math.pi**2 if sine else 16) / t**2
    require(
        speed < config["speed"] and accel < config["ramp"],
        "Lengthen the round trip for these limits",
    )
    require(
        # Both sides in milli units: mrad/s².
        accel * math.tau / 60 < config["peak"] * config["b0"] / protocol.scale("b0"),
        "Acceleration exceeds estimated peak current",
    )
    return config | {
        "period": period,
        "second_period": marks["second_period"],
        "profile": profile,
    }, packet + " " + protocol.encode(
        "oscillate",
        {"period": period if sine else -period, "second_period": second, "start": a},
    )


def setpoint(values, limits, schema):
    keys = protocol.fields("set")
    require(
        isinstance(values, dict) and values.keys() == set(keys),
        "Expected a complete stream update",
    )
    for name in keys:
        motor_schema.check(schema, name, values[name], limits, "impedance")
    return protocol.encode("set", values)


def connect(telemetry):
    """Open the paired XDrive and read the limits check and installed geometry."""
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
        fields = dict(item.split(b"=", 1) for item in line.split() if b"=" in item)
        geometry = {
            key: int(fields[key.encode()])
            for key in ("design", "lower_um", "upper_um")
            if key.encode() in fields
        }
        return port, firmware_limits.check_profile(line), geometry
    except Exception:
        port.close()
        raise


class Motor:
    """A browser must echo a recent device tick. Polling never feeds the watchdog."""

    def __init__(self, log=None):
        self.log = log
        self.lock = threading.Condition()
        self.deploying = False
        self.port = None
        self.token = None
        self.error = "Connect to the paired controller."
        self.samples = deque()
        self.run = None
        self.echo = None
        self.notice = ""
        self.config = None
        self.experiment = None
        self.live = None
        self.capture = None
        self.sweep = self.snaps = None
        self.calibration = None
        self.limits_issue = None

    def _configure(self):
        # Freeze policy for the entire connection, including the gates-off pause.
        self.schema = motor_schema.load()
        # Never persist the browser lease token. Reconnecting starts a new frame.
        self.frame = secrets.token_hex()
        self.learn_checked = None
        self.profile = self.profile_check = None
        self.supervision = self.schema["supervision"]
        self.telemetry = self.schema["telemetry"]
        self.samples = deque(maxlen=self.telemetry["buffer_samples"])

    def _close(self, reason):
        self.sweep = self.snaps = None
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
        previous = last_model = None
        saved = self.log.last_capture if self.log else None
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
                    if self.snaps:
                        event["snaps"] = self.snaps.status()
                    if self.log:
                        event["logWarning"] = self.log.warning
                        if self.log.last_capture != saved:
                            saved = self.log.last_capture
                            event["traceSaved"] = saved
                        model = self.log.model
                        snapshot = (
                            model.result
                            if model
                            and model.run == previous.run
                            and previous.state != "fault"
                            else None
                        )
                        if snapshot is not last_model:
                            event["rod"] = last_model = snapshot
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
            self.run = self.sweep = self.snaps = None
        elif (sample.tick - self.echo) % 2**32 >= self.supervision[
            "hold_ms"
        ] * TICKS_MS:
            # Keep the browser lease through the planned gates-off pause.
            self._write(self._delayed_stop())
        elif self.calibration and self.calibration.stop(sample):
            self.run = None
            self._write("STOP", "Calibration travel")
        elif self.sweep:
            if self.sweep.sample(sample):
                self._write("STOP", "Gravity sweep")
            if self.sweep.error:
                self.run = None
        elif (
            self.snaps
            and sample.state == "drive"
            and (reason := self.snaps.observe(sample))
        ):
            self.notice = f"{reason}. Stop requested. Try a longer snap period."
            self.run = self.snaps = None
            self._write("STOP", reason)

    def _delayed_stop(self):
        self.sweep = self.snaps = None
        self.notice = "Hold signal delayed. Stop requested. Check the connection."
        self.run = None
        return "STOP"

    def _collect(self, port):
        # Only after the idle/off acknowledgement. Interleave retrieval with
        # READ so STOP and browser telemetry remain responsive throughout.
        with self.lock:
            if self.port is not port:
                return
            key, words, *motion = self.capture
            prefix = f"{motion[0]}." if motion else ""
        for _ in range(4):
            with self.lock:
                if self.port is not port:
                    return
                self._write(f"TRACE {prefix}{len(words) // TRACE_BLOCK}")
            line = port.read_until(size=TRACE_BLOCK * 12)
            require(line.endswith(b"\n"), "Incomplete trace block")
            if line == b"\n":
                if motion and words:
                    break
                with self.lock:
                    if self.port is port:
                        self.capture = None
                        if not motion:
                            self.notice = "Probe incomplete. No fit."
                return
            chunk = list(map(int, line.split()))
            require(
                (len(chunk) == TRACE_BLOCK or (motion and 0 < len(chunk) < TRACE_BLOCK))
                and all(0 <= x < 2**32 for x in chunk),
                "Invalid trace data",
            )
            words.extend(chunk)
            full = self.schema["firmware"]["trace"]["samples"]
            if len(chunk) < TRACE_BLOCK or len(words) == full:
                break
        else:
            return
        if words:
            self.log.capture(key, words)
            with self.lock:
                if self.port is port:
                    self.capture = None
                    if not motion:
                        self.notice = "Probe saved. Open Recent runs for the fit."
                    elif not self.notice:
                        config = self.config or {}
                        hz = config.get("sample_rate", config.get("sample_hz", 1000))
                        self.notice = (
                            f"Trace received · {hz} Hz · {len(words) * 1000 // hz} ms."
                        )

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
                    if self.log:
                        recording = self.log.current
                        if (
                            recording
                            and recording["settings"]["mode"] != BALANCE
                            and recording["run"] == sample.run
                            and self.sweep is None
                            and sample.state == "idle"
                            and sample.gate_off
                        ):
                            self.capture = (recording["id"], [])
                            if recording["settings"]["mode"] != PROBE:
                                self.capture += (sample.run,)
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
                require(not self.deploying, "Firmware deployment in progress.")
                require(self.port is None, "Motor already in use")
                self._configure()
                require(
                    data.get("revision") == self.schema["revision"],
                    "Motor settings changed. Reload the page.",
                )
                self.port, self.limits_issue, board = connect(self.telemetry)
                self.token = secrets.token_urlsafe(24)
                self.capture = None
                self.seq = 0
                self.notice = self.limits_issue or ""
                self.run = None
                self.last_request = self.received = time.monotonic()
                threading.Thread(
                    target=self._reader, args=(self.port,), daemon=True
                ).start()
                return {"token": self.token, "board": board, "frame": self.frame}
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
            try:
                if action != "poll":
                    command = self._command(action, data)
                    if command:
                        self._write(
                            command, "Dashboard" if action == "stop" else "Hold delayed"
                        )
                        if action == "start" and self.log:
                            logged = self.config
                            if self.experiment is not None:
                                logged = logged | {
                                    "experiment": self.experiment,
                                    "observers": self.schema["observers"],
                                    "playground": self.schema["playground"],
                                }
                            if self.calibration:
                                logged = logged | {"calibration": self.calibration.leg}
                            if self.snaps:
                                logged = logged | {
                                    "snap_period": self.period,
                                    "tracking_mdeg": self.snaps.tolerance,
                                }
                            sample = self.samples[-1]
                            if sample.epoch is not None:
                                logged = logged | {
                                    "encoder_frame": f"{self.frame}.{sample.epoch}"
                                }
                            self.log.start(sample, logged, self.schema)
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
                not self.capture
                and self.run is None
                and self.samples
                and self.samples[-1].state == "idle"
                and self.samples[-1].ready
                and self.samples[-1].gate_off
                and time.monotonic() - self.received
                < self.supervision["silence_ms"] / 1000,
                "Wait for fresh idle telemetry with gates off.",
            )

        ready()
        self.profile = self.profile_check = None
        profile, _, _ = motor_formula.compile_profile(self.schema, data.get("formula"))
        require(
            data.get("identity") == profile.identity,
            "Preview changed. Review the formula again.",
        )
        try:
            for i, chunk in enumerate(profile.chunks()):
                if i and i % 8 == 0:
                    self.lock.wait(timeout=0.001)
                ready()
                self._write(chunk)
        except OSError as exc:
            self._close(str(exc))
            raise
        self.profile = profile
        return {"loaded": profile.identity}

    def _command(self, action, data):
        if action == "keep" and (
            self.run is None or data.get("run", self.run) != self.run
        ):
            return None
        if action == "stop":
            self.run = self.sweep = self.snaps = None
            self.lock.notify_all()
            return "STOP"
        if action == "start" and self.run is None:
            require(
                motor_schema.revision() == self.schema["revision"],
                "Motor settings changed. Reload the page.",
            )
        if (action == "test" and data.get("learn") is True) or (
            action == "start" and self.samples and self.samples[-1].learning
        ):
            spec = self.schema["modes"]["learn"]
            profile = learning_settings.load(spec["defaults_learn"])
            require(
                profile["version"] == data.get("learn_version"),
                "Learn links settings changed. Reload the page.",
            )
            if action == "start":
                require(
                    self.learn_checked == profile["version"],
                    "Rehearse the saved sweep before starting.",
                )
            spec.update(profile)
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
            if self.experiment is not None and echoed.state == "drive":
                payload = data.get("push")
                fields = motor_experiment.push(self.schema, self.config, payload)
                self.live = payload.copy()
                return f"PUSH {stamp} {self.run} {fields}"
            if self.snaps and echoed.state == "drive":
                target = self.snaps.command(stamp)
                self.live = {"angle": target}
                return f"INDEX {stamp} {self.run} {target}"
            if (
                self.config
                and self.config["mode"] == IMPEDANCE
                and echoed.state == "drive"
            ):
                target = data.get("target")
                fields = setpoint(target, self.config, self.schema)
                self.live = target.copy()
                return f"SET {stamp} {self.run} {fields}"
            return f"KEEP {stamp} {self.run}"
        require(not self.capture, "Reading trace data")
        require(not self.limits_issue, self.limits_issue or "")
        require(fresh, "Stale browser command. Check the connection.")
        continuing = action == "start" and data.get("gravity") == "up"
        require(
            s.ready
            and s.gate_off
            and s.state == "idle"
            and (continuing or self.run is None),
            "Wait for the controller to be ready with gates off",
        )
        self.notice = ""
        identity = data.get("identity")
        prefix = ""
        if identity is not None:
            require(
                self.profile and self.profile.identity == identity,
                "Load this formula with gates off first.",
            )
            require(
                not any(
                    data.get(k) is not None
                    for k in ("gravity", "experiment", "oscillation", "calibration")
                ),
                "Formula requires an ordinary drive or Learn links.",
            )
            prefix = f"PATH {self.profile.header} "
        if action == "test":
            self.profile_check = s.tick if prefix else None
            self.sweep = None
            if data.get("learn") is True:
                self.learn_checked = spec["version"]
                return (
                    prefix
                    + f"TEST RUST1 {s.tick} 8 {spec['fixed']['duration']} {spec['suffix']}"
                )
            return (
                prefix
                + f"TEST RUST1 {s.tick}"
                + (" 7" if data.get("balance") is True else "")
            )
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
        require(
            ("balance" in data) == (s.balance_design is not None),
            "Run Check for this mode",
        )
        if "balance" in data:
            require(
                not any(
                    data.get(k) is not None
                    for k in ("gravity", "oscillation", "experiment")
                ),
                "Conflicting balance commands",
            )
        self.experiment = data.get("experiment")
        if self.experiment is not None:
            require(
                data.get("gravity") is None,
                "No gravity sequence during a playground run",
            )
        self.calibration = None
        if "calibration" in data:
            require(
                data.get("gravity") is None
                and self.experiment is None
                and "balance" not in data,
                "Calibration cannot restart or run an experiment.",
            )
            self.calibration = Calibration(self.schema, data, s)
        if continuing:
            require(
                self.sweep
                and self.run == self.sweep.run == data.get("reference")
                and self.sweep.ready(echoed)
                and (s.tick - self.echo) % 2**32 + age * TICKS_S
                < self.supervision["hold_ms"] * TICKS_MS,
                "No active sweep hold",
            )
            self.config = self.sweep.upright(s)
            config = (
                wire_settings(self.config, indexed=True)
                + " "
                + protocol.encode("indexed", {"reference_mdeg": s.position})
            )
            self.snaps = SnapCycle(
                self.config["goal"],
                1 if self.sweep.goal > 0 else -1,
                self.period,
                self.schema["motion"]["snaps"]["position_tolerance_deg"],
            )
            self.sweep = None
        else:
            require(data.get("gravity") in (None, "sweep"), "Invalid gravity command")
            self.config = data.get("settings")
            self.sweep = self.snaps = None
            if "balance" in data:
                require(
                    data.get("rig_version") == self.schema["rig"]["version"],
                    "Rig changed. Reload before starting.",
                )
                self.config, config = balance(
                    self.schema, self.config, data["balance"], s
                )
            elif "oscillation" in data:
                require(
                    data.get("gravity") is None and self.experiment is None,
                    "Conflicting movement modes",
                )
                self.config, config = oscillation(
                    self.schema, self.config, data["oscillation"], s
                )
            elif data.get("gravity") == "sweep":
                validate_fields(self.config, motor_schema.bounds())
                require(
                    self.config["travel"] > round(self.schema["snap_margin"] * 1000),
                    "Snap travel must exceed the quarter turn and tracking tolerance",
                )
                self.period = data.get("snap_period")
                motor_schema.check(
                    self.schema, "snap_period", self.period, self.config, "gravity"
                )
                self.sweep = Sweep(
                    s.tick, self.config, data.get("snap_speed"), self.schema
                )
                require(
                    self.sweep.position["speed"] * 6 * self.period > STEP * 1000,
                    "Snap period too short for a quarter turn at the selected speed limit",
                )
                self.config = dict(
                    self.config,
                    duration=min(
                        self.config["duration"] or self.sweep.timeout_ms,
                        self.sweep.timeout_ms,
                    ),
                )
                # Check the original timer against the form bounds before the sweep
                # applies its own timeout. Only the remainder goes to position.
                config = wire_settings(self.config)
            else:
                config = settings(self.config, self.schema)
        if prefix:
            require(
                s.formula_checked and self.profile_check == s.run,
                "Check this formula before running.",
            )
            self.profile.check(self.config)
            self.config = self.config | {"formula": self.profile.metadata}
        else:
            require(not s.formula_checked, "Run Check for a constant target.")
        self.config = self.config.copy()
        self.live = {"angle": self.snaps.target} if self.snaps else None
        self.run = self.echo = s.tick
        if self.experiment is not None:
            extra = motor_experiment.start(self.schema, self.config, self.experiment)
            return f"LAB RUST1 {s.tick} {config} {extra}"
        return prefix + f"RUN RUST1 {s.tick} {config}"
