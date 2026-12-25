import json
import sqlite3
import tempfile
import threading
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

from robot.dashboard import hardware, motor_runs, motor_schema
from robot.rust_report import Sample
from tests.dashboard.motor_test import CONFIG, REPORT
from tests.dashboard.setups import bare


class RunLogTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "runs.sqlite3"
        self.schema = motor_schema.load()
        self.log = motor_runs.RunLog(self.path)
        self.addCleanup(self.log.close)
        self.idle = Sample.parse(REPORT)
        self.drive = replace(
            self.idle, run=30000, state="drive", tick=30400, gate_off=False
        )

    def saved(self):
        self.log.pending.join()
        summary = self.log.read()["runs"][0]
        return self.log.read(summary["id"])["runs"][0]

    def test_release_before_ack_and_first_fault_preserved(self):
        self.log.start(self.idle, CONFIG, self.schema)
        self.log.stop("Dashboard")
        self.log.stop("Disconnect")
        self.log.report(self.idle)
        self.log.report(self.drive)
        self.log.report(replace(self.drive, tick=30800, state="stopping"))
        fault = replace(
            self.drive,
            tick=31200,
            state="fault",
            fault="DECAY",
            q=98,
            d=-152,
            speed=20599,
            gate_off=True,
        )
        self.log.report(fault)
        self.log.report(replace(fault, q=0))
        self.log.finish()
        run = self.saved()
        self.assertEqual(run["outcome"], "Fault · DECAY")
        self.assertEqual(run["stop"]["reason"], "Dashboard")
        self.assertEqual(run["version"], 8)
        self.assertFalse(run["gaps"])
        self.assertEqual([s["tick"] for s in run["samples"]], [30400, 30800, 31200])
        self.assertEqual(run["samples"][-1]["q"], 98)
        self.assertTrue(run["samples"][-1]["gate_off"])

    def test_gate_off_restart_stores_fault_without_powered_run(self):
        raw = (
            Path(__file__).resolve().parents[2] / "firmware/rust/tests/restart.txt"
        ).read_bytes()
        fault = Sample.parse(raw)
        self.assertEqual(fault.aperture["phase"], "gate-off restart")
        self.assertEqual(fault.aperture["actual"]["PB15"], 0)
        self.assertEqual(fault.aperture["expected"]["PB15"], 1)
        self.assertEqual(fault.restart["handoff"], 1926)
        self.assertEqual(fault.restart["pending"]["compare"], [2100] * 3)
        final, pause = fault.restart["stages"]
        self.assertEqual(final["compare"], [2879, 2840, 513])
        self.assertFalse(any(pause["actual"].values()))
        self.assertEqual(pause["ccer"], 0)
        # Reconstruct a successful restart from the measured packet layout.
        word = 3829 | (1 << 16) | (7 << 17) | (112 << 20) | (1 << 28)
        suffix = raw.split(b" RESTART ")[1].replace(
            b" 0 1365 32852 2100", f" {word} 1365 32852 2100".encode()
        )
        idle = Sample.parse(REPORT.strip() + b" RESTART " + suffix)
        self.assertEqual(idle.restart["stages"][-1]["actual"]["PB15"], 1)
        self.assertIsNone(idle.restart["pending"])
        self.log.restart(idle, 1)
        self.log.restart(fault, 1)
        self.log.pending.join()
        with sqlite3.connect(self.path) as db:
            reports = db.execute("SELECT report FROM restarts").fetchall()
            self.assertEqual(db.execute("SELECT COUNT(*) FROM runs").fetchone()[0], 0)
        self.assertEqual(len(reports), 1)
        self.assertEqual(json.loads(reports[0][0])["restart"], fault.restart)
        for bad in [
            raw.replace(b"1926", b"-1"),
            raw.replace(b" 2840 ", b" 65536 "),
            raw.replace(b" 855797 ", b" 0 "),
            raw.strip()[:-6],
        ]:
            with self.assertRaises(ValueError):
                Sample.parse(bad)

    def test_aperture_fault_with_balance_suffix_survives_history(self):
        raw = (
            Path(__file__).resolve().parents[2] / "firmware/rust/tests/aperture.txt"
        ).read_bytes()
        line = raw.replace(b" PINS", b" BAL 1234 -23 PINS")
        sample = Sample.parse(line)
        self.assertTrue(sample.gate_off)
        self.assertEqual(sample.balance_design, 1234)
        self.assertEqual(sample.upper_mdeg, -23)
        self.log.start(self.idle, CONFIG, self.schema)
        self.log.report(sample)
        run = self.saved()
        self.assertEqual(run["outcome"], "Fault · APERTURE")
        snapshot = run["samples"][-1]["aperture"]
        self.assertEqual(snapshot["phase"], "drive")
        self.assertEqual(snapshot["count"], 3176)
        self.assertEqual(snapshot["direction"], "down")
        self.assertEqual(
            snapshot["actual"],
            {"PA8": 0, "PA9": 1, "PA10": 0, "PB12": 1, "PB13": 0, "PB14": 1, "PB15": 1},
        )
        self.assertEqual(
            snapshot["expected"], snapshot["actual"] | {"PA9": 0, "PB13": 1}
        )
        legacy = line.split(b" PINS")[0]
        self.assertIsNone(Sample.parse(legacy).aperture)
        for bad in [
            line.replace(b" 25 BAL", b" 24 BAL"),
            legacy + b" PINS 0",
            legacy + b" PINS -1",
            legacy + b" PINS 536870912",
        ]:
            with self.assertRaises(ValueError):
                Sample.parse(bad)

    def test_runs_keep_the_hardware_they_used(self):
        self.log.start(self.idle, CONFIG, self.schema)
        self.log.finish()
        used = hardware.snapshot(self.schema["hardware"])
        self.assertEqual(self.saved()["hardware"], used)
        # Runs from before configurations, one of them with its pendulum.
        rig = {"values": used["values"], "measured": ["nm_a"], "version": "v"}
        with sqlite3.connect(self.path) as db:
            for key, settings in (
                ("blank", {"mode": 1}),
                ("other", {"mode": 2}),
                ("sweep", {"mode": 8, "rig": rig}),
            ):
                summary = {
                    "id": key,
                    "version": 8,
                    "count": 0,
                    "outcome": "Idle",
                    "settings": settings,
                }
                db.execute("INSERT INTO runs VALUES (?, ?)", (key, json.dumps(summary)))

        def found(key):
            return self.log.read(key)["runs"][0]["hardware"]

        self.assertIsNone(found("blank"))
        self.assertEqual(found("sweep")["measured"], ["nm_a"])
        motor = hardware.snapshot(bare()["hardware"])
        with self.assertRaisesRegex(ValueError, "recorded its hardware"):
            self.log.assign(["sweep"], motor)
        self.assertEqual(self.log.assign(["blank"], motor), 1)
        self.assertEqual(found("blank"), motor | {"assigned": True})
        self.assertEqual(self.log.assign(None, used), 1)
        self.assertEqual(found("other")["kind"], "pendulum")
        self.assertEqual(found("blank")["kind"], "motor")
        self.assertEqual(self.log.assign(["blank"], used), 1)
        self.assertEqual(found("blank")["kind"], "pendulum")

    def test_only_rust_logs_are_visible(self):
        self.log.start(self.idle, CONFIG, self.schema)
        self.log.finish()
        run = self.saved()
        with sqlite3.connect(self.path) as db:
            db.execute("INSERT INTO runs VALUES (?, ?)", ("old", '{"version": 7}'))
        self.assertEqual([r["id"] for r in self.log.read()["runs"]], [run["id"]])
        self.assertEqual(self.log.read("old")["runs"], [])

    def test_incomplete_on_restart_and_disconnect(self):
        self.log.start(self.idle, CONFIG, self.schema)
        self.log.report(replace(self.drive, tick=30900))
        self.assertEqual(self.saved()["outcome"], "Recording")
        other = motor_runs.RunLog(self.path)
        self.addCleanup(other.close)
        self.assertEqual(other.read()["runs"][0]["outcome"], "Incomplete")
        self.log.finish()
        self.assertEqual(self.saved()["outcome"], "Disconnected")
        self.assertTrue(self.saved()["gaps"])

    def test_reused_ticks_and_retention_keep_latest_stop(self):
        self.schema["history"].update(max_runs=2, max_samples=1)
        for _ in range(3):
            self.log.start(self.idle, CONFIG, self.schema)
            self.log.report(self.drive)
            self.log.report(
                replace(self.drive, tick=30800, state="idle", gate_off=True)
            )
        run = self.saved()
        self.assertEqual(len(self.log.read()["runs"]), 2)
        self.assertEqual(run["outcome"], "Idle")
        self.assertTrue(run["gaps"])
        self.assertEqual(len(run["samples"]), 1)
        self.assertEqual(run["samples"][0]["state"], "idle")
        self.assertEqual(self.log.read("' OR 1=1")["runs"], [])

    def test_blocked_disk_drops_data_without_blocking_producer(self):
        started, release = threading.Event(), threading.Event()
        store = self.log._store

        def delayed(*args):
            started.set()
            release.wait(3)
            store(*args)

        with patch.object(self.log, "_store", delayed):
            self.log.start(self.idle, CONFIG, self.schema)
            self.assertTrue(started.wait(1))
            try:
                for _ in range(self.log.pending.maxsize + 1):
                    self.log.report(self.drive)
                self.assertIn("full", self.log.warning)
            finally:
                release.set()
            self.log.pending.join()
            self.log.finish()
            self.assertTrue(self.saved()["gaps"])

    def test_storage_error_is_visible(self):
        self.path.mkdir()
        self.log.start(self.idle, CONFIG, self.schema)
        self.log.pending.join()
        self.assertIn("storage", self.log.warning)

    def test_probe_trace_is_bound_to_recording(self):
        self.log.start(self.idle, dict(CONFIG, mode=4), self.schema)
        self.log.report(self.drive)
        self.log.report(replace(self.idle, tick=30800, run=30000))
        key = self.saved()["id"]
        self.log.capture(key, [123] * 4096)
        self.assertEqual(self.saved()["trace"], [123] * 4096)
        self.assertNotIn("trace", self.log.read()["runs"][0])

    def test_motion_capture_is_separate_from_legacy_and_probe_runs(self):
        self.log.start(self.idle, CONFIG, self.schema)
        self.log.report(replace(self.drive, state="idle", gate_off=True))
        key = self.saved()["id"]
        self.assertEqual(self.log.motion_traces(), [])
        self.log.capture(key, [123] * 1000)
        self.assertNotIn("trace", self.saved())
        self.assertEqual(self.log.motion_traces()[0]["gain"], CONFIG["b0"] / 100)
        self.assertNotIn("words", self.log.motion_traces()[0])
        self.assertEqual(self.log.motion_traces([key])[0]["words"], [123] * 1000)
        self.log.start(self.idle, dict(CONFIG, mode=4), self.schema)
        self.log.finish()
        self.log.capture(self.saved()["id"], [129] * 4096)
        self.assertIn("trace", self.saved())
        self.assertEqual(len(self.log.motion_traces()), 1)
