import tempfile
import threading
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

from robot.dashboard import motor_runs
from robot.servo_report import Sample
from tests.dashboard.motor_test import ADJUSTABLE, SERVO4


class RunLogTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "runs.sqlite3"
        self.log = motor_runs.RunLog(self.path)
        self.addCleanup(self.log.close)
        self.idle = replace(Sample.parse(SERVO4), version=5)
        self.drive = replace(self.idle, run=30000, state="drive", tick=30400)

    def saved(self):
        self.log.pending.join()
        summary = self.log.read()["runs"][0]
        return self.log.read(summary["id"])["runs"][0]

    def test_release_before_ack_and_first_fault_preserved(self):
        self.log.start(self.idle, ADJUSTABLE)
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
        self.assertEqual(run["version"], 5)
        self.assertFalse(run["gaps"])
        self.assertEqual([s["tick"] for s in run["samples"]], [30400, 30800, 31200])
        self.assertEqual(run["samples"][-1]["q"], 98)
        self.assertTrue(run["samples"][-1]["gate_off"])

    def test_incomplete_on_restart_and_disconnect(self):
        self.log.start(self.idle, ADJUSTABLE)
        self.log.report(replace(self.drive, tick=30900))
        self.assertEqual(self.saved()["outcome"], "Recording")
        other = motor_runs.RunLog(self.path)
        self.addCleanup(other.close)
        self.assertEqual(other.read()["runs"][0]["outcome"], "Incomplete")
        self.log.finish()
        self.assertEqual(self.saved()["outcome"], "Disconnected")
        self.assertTrue(self.saved()["gaps"])

    def test_reused_ticks_and_retention_keep_latest_stop(self):
        with (
            patch.object(motor_runs, "MAX_RUNS", 2),
            patch.object(motor_runs, "MAX_SAMPLES", 1),
        ):
            for _ in range(3):
                self.log.start(self.idle, ADJUSTABLE)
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
            self.log.start(self.idle, ADJUSTABLE)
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
        self.log.start(self.idle, ADJUSTABLE)
        self.log.pending.join()
        self.assertIn("storage", self.log.warning)
