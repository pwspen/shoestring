"""Mode-specific rehearsal, supervised RUN and saved balance reports."""

import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from robot.dashboard import motor, motor_runs, motor_schema
from robot.rust_report import Sample
from tests.dashboard.rust_motor_test import DRIVE, IDLE


class BalanceTest(unittest.TestCase):
    def setUp(self):
        self.schema = motor_schema.load()
        mode = self.schema["modes"]["balance"]
        self.design = mode["design"]
        self.idle = Sample.parse(IDLE.strip() + f" BAL {self.design} 0".encode())
        self.mark = {"zero": 0, "run": self.idle.run}
        self.config = dict(self.schema["packet"], mode=7, **mode["fixed"])

    def test_special_packet(self):
        config, line = motor.balance(self.schema, self.config, self.mark, self.idle)
        self.assertEqual(config["balance_design"], self.design)
        self.assertTrue(line.endswith(f" 0 {self.design}"))
        with self.assertRaises(ValueError):
            motor.settings(self.config, self.schema)
        for fields, mark, idle in [
            ({"peak": 1001}, {}, {}),
            ({"duration": 0}, {}, {}),
            ({"goal": 1}, {}, {}),
            ({}, {"zero": 37}, {}),
            ({}, {"run": 1}, {}),
            ({}, {}, {"balance_design": None}),
            ({}, {}, {"gate_off": False}),
        ]:
            with self.assertRaises(ValueError):
                motor.balance(
                    self.schema,
                    self.config | fields,
                    self.mark | mark,
                    replace(self.idle, **idle),
                )

    def test_recording_retains_both_angles_and_stop(self):
        drive = Sample.parse(DRIVE.strip() + f" BAL {self.design} -1345".encode())
        with tempfile.TemporaryDirectory() as tmp:
            log = motor_runs.RunLog(Path(tmp) / "runs.sqlite3")
            try:
                log.start(self.idle, self.config, self.schema)
                key = log.current["id"]
                log.report(drive)
                log.stop("Dashboard")
                log.report(replace(self.idle, run=drive.run, tick=drive.tick + 400))
            finally:
                log.close()
            run = log.read(key)["runs"][0]
            self.assertEqual(run["outcome"], "Dashboard")
            sample = run["samples"][0]
            self.assertEqual(
                (sample["position"], sample["upper_mdeg"], sample["q"]), (6, -1345, -90)
            )
