import json
import unittest
from unittest.mock import Mock, patch

from robot.dashboard import angle
from tests.dashboard.motor_test import REPORT
from tests.dashboard.rust_motor_test import DRIVE


class AngleTest(unittest.TestCase):
    def test_uses_paired_connection(self):
        with patch.object(angle.motor, "connect") as connect:
            self.assertIs(angle.connect(), connect.return_value)
            connect.assert_called_once()

    def test_idle_only_and_read_only(self):
        reader = Mock()
        reader.write.side_effect = len
        reader.read_until.side_effect = [REPORT, REPORT]
        good, error = map(json.loads, angle.lines(reader))
        self.assertEqual(good, {"rotor": 1616, "tick": 30000, "bus": 1564})
        self.assertIn("Stale", error["error"])
        self.assertEqual(
            [c.args[0] for c in reader.write.call_args_list], [b"READ\n"] * 2
        )

    def test_refuses_motion_malformed_and_truncated_reports(self):
        for line in (DRIVE, b"unknown\n", REPORT[:-1], b""):
            reader = Mock()
            reader.write.side_effect = len
            reader.read_until.return_value = line
            (error,) = angle.lines(reader)
            self.assertIn("error", json.loads(error))
            reader.write.assert_called_once_with(b"READ\n")
