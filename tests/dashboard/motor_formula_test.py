"""Formula samples, disconnected preview and supervised gate-off upload."""

import time
import unittest
import zlib
from dataclasses import replace
from unittest.mock import Mock

import numpy as np

from robot.dashboard import motor, motor_schema
from robot.dashboard import motor_formula as formula
from robot.rust_report import Sample
from tests.dashboard.rust_motor_test import DRIVE, IDLE, RUN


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
        self.schema["rig"]["values"]["nm_a"] = 2.0
        data = self.data | {
            "mode": "torque",
            "unit": "N·m",
            "expression": "0.2",
            "nm_a": 2.0,
        }
        result = formula.preview(self.schema, data)
        self.assertEqual(result["points"][0], [0, 0.2, 0.008])
        self.assertEqual(result["limited_ms"], 24)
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
        self.assertEqual(send("upload", formula=data)["loaded"], identity)
        m.port.write.assert_called_with(b"DATA 0 64009cff0000\n")
        with self.assertRaisesRegex(ValueError, "Formula requires"):
            m._command(
                "start", {"tick": idle.tick, "identity": identity, "calibration": 1}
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
        with self.assertRaisesRegex(ValueError, "changed"):
            m.profile.check(m.config | {"duration": 4})
        self.assertEqual(
            Sample.parse(DRIVE.strip() + b" PATH -100").formula_target, -100
        )
        send("stop")
        m.port.write.assert_called_with(b"STOP\n")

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
            rig_version=m.schema["rig"]["version"],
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
