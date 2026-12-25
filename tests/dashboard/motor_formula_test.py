"""Formula samples, disconnected preview and supervised gate-off upload."""

import math
import queue
import threading
import time
import unittest
import zlib
from dataclasses import replace
from unittest.mock import Mock, patch

import numpy as np

from robot.dashboard import motor, motor_schema
from robot.dashboard import motor_formula as formula
from robot.rust_report import Sample
from tests.dashboard.rust_motor_test import DRIVE, IDLE, RUN


class SlowBoard:
    """An idle board that drains USB as slowly as the XDrive was measured to,
    behind the 16 writes Linux queues for it."""

    BYTE_S = 9e-6

    def __init__(self):
        self.data = 0
        self.start = time.monotonic()
        self.inbox, self.outbox = queue.Queue(16), queue.Queue()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while (line := self.inbox.get()) is not None:
            time.sleep(len(line) * self.BYTE_S)
            if line.startswith(b"DATA"):
                self.data += len(line)
            if line == b"READ\n":
                fields = IDLE.split()
                ticks = int((time.monotonic() - self.start) * 20_000)
                fields[1] = str(1 + ticks).encode()
                self.outbox.put(b" ".join(fields) + b"\n")

    def write(self, line):
        self.inbox.put(line, timeout=1)
        return len(line)

    def read_until(self, size=0):
        try:
            return self.outbox.get(timeout=0.08)
        except queue.Empty:
            return b""

    def close(self):
        self.inbox.put(None)


class FormulaTest(unittest.TestCase):
    def setUp(self):
        self.schema = motor_schema.load()
        self.settings = RUN | {"duration": 30000, "goal": 0}
        self.data = {
            "mode": "velocity",
            "unit": "rpm",
            "expression": "8*sin(2*pi*0.5*t)",
            "settings": self.settings,
        }

    def test_math_only(self):
        np.testing.assert_allclose(
            formula.evaluate("where(t<T/2, 2^2, -max(1,cos(t)))", 4), [4, 4, -1, -1]
        )
        for invalid in (
            "",
            "t.shape",
            "a=5",
            "__import__('os')",
            "[0]*50000",
            "1/t",
            "sqrt(-1)",
            "exp(10000)",
            "sin(t,t)",
            "2**1024",
            "[t for t in t]",
            "sin(" * 128 + "t" + ")" * 128,
        ):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                formula.evaluate(invalid, 4)

    def test_profile_matches_preview_and_wire(self):
        profile, values, factor = formula.compile_profile(self.schema, self.data)
        self.assertEqual(len(values), 30000)
        self.assertEqual(values[500], 8000)
        self.assertEqual(values[1500], -8000)
        raw = bytearray()
        for line in profile.chunks():
            self.assertLess(len(line), 512)
            op, offset, chunk = line.split()
            self.assertEqual(op, "DATA")
            self.assertEqual(int(offset), len(raw) // 2)
            raw.extend(bytes.fromhex(chunk))
        self.assertEqual(profile.header, f"1 30000 1 {zlib.crc32(raw)}")
        preview = formula.preview(self.schema, self.data)
        self.assertEqual(preview["identity"], profile.identity)
        self.assertGreater(preview["limited_ms"], 0)
        for i, requested, _ in preview["points"]:
            self.assertEqual(requested, values[i] / factor)
        self.assertEqual(np.frombuffer(raw, "<i2").tolist(), values.tolist())

    def test_bounds_and_resolution(self):
        for mode, unit, expression in (
            ("velocity", "rpm", "61"),
            ("position", "°", "10"),
            ("torque", "A", "-0.20001"),
            ("learn", "A", "where(t==0.001,1,0)"),
            ("balance", "A", "0"),
            ("velocity", "A", "0"),
        ):
            with self.subTest(mode=mode), self.assertRaises(ValueError):
                formula.preview(
                    self.schema,
                    self.data | {"mode": mode, "unit": unit, "expression": expression},
                )
        for duration in (0, -1, self.schema["firmware"]["trajectory"]["samples"] + 1):
            with self.assertRaises(ValueError):
                formula.preview(
                    self.schema,
                    self.data | {"settings": self.settings | {"duration": duration}},
                )
        result = formula.preview(self.schema, self.data | {"expression": "60"})
        self.assertEqual(result["resolution"], 0.002)
        self.assertEqual(result["points"][0][1], 60)

    def test_short_pulse_and_fixed_speed_guard(self):
        result = formula.preview(
            self.schema, self.data | {"expression": "where(t==1.234,1,0)"}
        )
        values = {i: x for i, x, _ in result["points"]}
        self.assertEqual([values[i] for i in range(1233, 1236)], [0, 1, 0])
        trip = self.schema["firmware"]["motion"]["speed_trip_mrpm"]
        with self.assertRaisesRegex(ValueError, "speed"):
            formula.preview(
                self.schema,
                self.data
                | {
                    "expression": str((trip + 1) / 1000),
                    "settings": self.settings | {"speed": trip * 2},
                },
            )

    def test_torque_conversion_and_slew(self):
        self.schema["hardware"]["values"]["nm_a"] = 2.0
        data = self.data | {
            "mode": "torque",
            "unit": "N·m",
            "expression": "0.2",
            "nm_a": 2.0,
        }
        result = formula.preview(self.schema, data)
        slew = self.schema["firmware"]["motion"]["slew_ma_per_ms"]
        self.assertEqual(result["points"][0], [0, 0.2, slew * 2 / 1000])
        self.assertEqual(result["limited_ms"], math.ceil(100 / slew) - 1)
        with self.assertRaises(ValueError):
            formula.preview(self.schema, data | {"nm_a": 1})

    def test_upload_check_and_start(self):
        m = motor.Motor()
        m._configure()
        m.port = Mock()
        m.port.write.side_effect = len
        m.token = "owner"
        m.seq = 0
        idle = Sample.parse(IDLE)
        m.samples.append(idle)
        data = self.data | {
            "settings": self.settings | {"duration": 3},
            "expression": "where(t==0,0.1,where(t<0.002,-0.1,0))",
        }
        identity = formula.preview(m.schema, data)["identity"]

        def send(action, **kw):
            m.received = time.monotonic()
            return m.request(
                dict(
                    action=action,
                    token=m.token,
                    seq=m.seq + 1,
                    tick=m.samples[-1].tick,
                    identity=identity,
                    stream=True,
                    **kw,
                )
            )

        m.samples.append(Sample.parse(DRIVE))
        with self.assertRaisesRegex(ValueError, "idle"):
            send("upload", formula=data)
        m.port.write.assert_not_called()
        m.samples.append(idle)
        # No reader runs here, so every wait gets its report at once.
        m.lock.wait_for = lambda *_, **__: setattr(m, "received", time.monotonic())
        self.assertEqual(send("upload", formula=data)["loaded"], identity)
        del m.lock.wait_for
        m.port.write.assert_called_with(b"DATA 0 64009cff0000\n")
        with self.assertRaisesRegex(ValueError, "playground"):
            m._command(
                "start", {"tick": idle.tick, "identity": identity, "experiment": 1}
            )
        send("test")
        m.port.write.assert_called_with(b"PATH 1 3 1 1806272030 TEST RUST1 50001\n")
        checked = Sample.parse(IDLE.strip() + b" PATH")
        self.assertTrue(checked.formula_checked)
        m.samples.append(replace(checked, tick=70001, run=idle.tick))
        send("start", settings=data["settings"])
        self.assertTrue(
            m.port.write.call_args.args[0].startswith(
                b"PATH 1 3 1 1806272030 RUN RUST1 70001 1 0 "
            )
        )
        self.assertEqual(m.config["formula"]["expression"], data["expression"])
        # The run's drive reports now carry the parts of the disturbance.
        self.assertIsNone(m.mechanism.update(m.samples[-1])["parts"])
        drive = replace(Sample.parse(DRIVE), tick=70401, run=70001)
        self.assertIn("friction", m.mechanism.update(drive)["parts"])
        with self.assertRaisesRegex(ValueError, "changed"):
            m.profile.check(m.config | {"duration": 4})
        self.assertEqual(
            Sample.parse(DRIVE.strip() + b" PATH -100").formula_target, -100
        )
        send("stop")
        m.port.write.assert_called_with(b"STOP\n")

    def test_loop_has_no_time_limit(self):
        data = self.data | {
            "settings": self.settings | {"duration": 3},
            "expression": "t*1000",
        }
        once = formula.compile_profile(self.schema, data)[0]
        loop = formula.compile_profile(self.schema, data | {"loop": True})[0]
        # The board gets the same samples. Only the run's time limit differs.
        self.assertEqual((loop.raw, loop.header), (once.raw, once.header))
        self.assertNotEqual(loop.identity, once.identity)
        self.assertEqual(loop.metadata["loop_ms"], 3)
        self.assertNotIn("loop_ms", once.metadata)
        loop.check(data["settings"] | {"mode": 1, "duration": 0})
        with self.assertRaisesRegex(ValueError, "changed"):
            loop.check(data["settings"] | {"mode": 1})
        values = [0, 1000, 2000]
        self.assertEqual([loop.at(ms) for ms in range(7)], [*values, *values, 0])
        self.assertEqual([once.at(ms) for ms in range(5)], [*values, 2000, 2000])
        for bad in ({"loop": 1}, {"loop": True, "mode": "learn", "unit": "A"}):
            with self.subTest(bad), self.assertRaisesRegex(ValueError, "loop"):
                formula.compile_profile(self.schema, data | bad)

    def test_loop_waits_for_firmware_that_repeats(self):
        m = motor.Motor()
        m._configure()
        m.port = Mock()
        m.port.write.side_effect = len
        m.token = "owner"
        m.samples.append(Sample.parse(IDLE))
        m.lock.wait_for = lambda *_, **__: setattr(m, "received", time.monotonic())

        def upload(**changes):
            data = self.data | {"loop": True, "expression": "0.1"} | changes
            data["settings"] = self.settings | {"duration": 4}
            m.seq, m.received = 1, time.monotonic()
            identity = formula.compile_profile(m.schema, data)[0].identity
            request = {"token": "owner", "seq": 1, "formula": data}
            return m._upload(request | {"identity": identity})

        with self.assertRaisesRegex(ValueError, "firmware"):
            upload()
        m.port.write.assert_not_called()
        upload(loop=False)
        # The server repeats an impedance formula, whatever the firmware.
        upload(mode="impedance", unit="°")
        m.loops = True
        upload()

    def test_upload_keeps_telemetry_fresh_over_slow_usb(self):
        port = SlowBoard()
        self.addCleanup(port.close)
        m = motor.Motor()
        self.addCleanup(m.close)
        m._configure()
        with patch.object(motor, "connect", return_value=(port, None, {})):
            revision = m.schema["revision"]
            token = m.request({"action": "connect", "revision": revision})["token"]
        with m.lock:
            self.assertTrue(m.lock.wait_for(lambda: m.samples, timeout=1))
        data = self.data | {
            "expression": "0.1",
            "settings": self.settings | {"duration": 4000},
        }
        identity = formula.compile_profile(m.schema, data)[0].identity
        for seq in (1, 2, 3):
            result = m.request(
                {
                    "action": "upload",
                    "token": token,
                    "seq": seq,
                    "formula": data,
                    "identity": identity,
                }
            )
            self.assertEqual(result, {"loaded": identity})
        self.assertGreater(port.data, 3 * 16_000)

    def test_learning_keeps_rehearsal_and_feedback(self):
        m = motor.Motor()
        m._configure()
        spec = m.schema["modes"]["learn"]
        idle = Sample.parse(IDLE)
        m.samples.append(idle)
        m.received = time.monotonic()
        data = self.data | {
            "mode": "learn",
            "unit": "A",
            "expression": "0.01",
            "settings": spec["fixed"],
        }
        m.profile, _, _ = formula.compile_profile(m.schema, data)
        params = {
            "tick": idle.tick,
            "identity": m.profile.identity,
            "learn": True,
            "learn_version": spec["version"],
        }
        self.assertTrue(m._command("test", params).endswith(spec["suffix"]))
        checked = Sample.parse(
            IDLE.strip() + f" LEARN2 {spec['design']} 0 PATH REF 2 0".encode()
        )
        self.assertEqual(
            (checked.epoch, checked.origin, checked.formula_checked), (2, 0, True)
        )
        m.samples.append(replace(checked, run=idle.tick))
        params.update(
            settings=m.schema["packet"] | {"mode": 8} | spec["fixed"],
            balance={"zero": 0, "run": idle.tick},
        )
        self.assertTrue(m._command("start", params).endswith(spec["suffix"]))
        self.assertEqual(m.config["centering"], spec["values"]["centering"])
        self.assertEqual(m.config["formula"]["unit"], "A")
        sample = Sample.parse(
            DRIVE.strip() + f" LEARN2 {spec['design']} 123 PATH 10 REF 2 -19".encode()
        )
        self.assertEqual((sample.upper_mdeg, sample.formula_target), (123, 10))
        self.assertEqual((sample.epoch, sample.origin), (2, -19))
