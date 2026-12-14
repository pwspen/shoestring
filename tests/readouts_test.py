import math
import unittest
from unittest import mock

from robot import readouts


class ReadoutsTest(unittest.TestCase):
    def test_usage_is_share_of_the_lower_limit(self) -> None:
        joint = {"load": -20.0, "torque_limit": 50.0, "max_torque_limit": 40.0}
        self.assertEqual(readouts.usage(joint), 50.0)
        self.assertEqual(readouts.usage({"load": 30.0}), 30.0)  # no limit read yet

    def test_load_limit_and_grip_limit(self) -> None:
        settings = {"load_limit": 80, "grip_limit": 40}
        self.assertEqual(readouts.load_limit("elbow_flex", settings), 80)
        self.assertEqual(readouts.load_limit("gripper", settings), 40)
        self.assertEqual(
            readouts.load_limit("gripper", {"load_limit": 80, "grip_limit": None}), 80
        )

    def test_notes(self) -> None:
        self.assertIsNone(readouts.note("a", {}, "°"))
        held = readouts.note("a", {"limited": True, "target": 10, "goal": 7}, "°")
        self.assertEqual(held and held[0], "WARN")
        self.assertIn("3.0°", held[1] if held else "")
        alarm = readouts.note("a", {"alarms": ["overload"], "limited": True}, "°")
        self.assertEqual(alarm, ("ERROR", "a: alarm overload"))

    def test_logs_one_entity_per_quantity_and_events_on_change(self) -> None:
        joints = {
            "a": {"load": 10.0, "current": 5},
            "b": {"load": 20.0, "limited": True},
        }
        with mock.patch.object(readouts, "rr") as rr:
            shown = readouts.Readouts()
            shown.show({"joints": joints, "settings": {"load_limit": 80}})
            paths = [c.args[0] for c in rr.log.call_args_list]
            self.assertEqual(paths.count("usage"), 2)  # style once, values once
            self.assertIn("readings/current", paths)
            self.assertEqual(paths.count("events"), 1)
            values = [c.args[0] for c in rr.Scalars.call_args_list]
            self.assertIn([10.0, 20.0], values)
            self.assertEqual(len(values), 3)  # usage, limit, current: nothing else read
            current = next(v for v in values if len(v) == 2 and math.isnan(v[1]))
            self.assertEqual(current[0], 5.0)
            rr.log.reset_mock()
            shown.show({"joints": joints, "settings": {}})  # within INTERVAL
            rr.log.assert_not_called()

    def test_blueprint_builds(self) -> None:
        self.assertIsNotNone(readouts.blueprint())


if __name__ == "__main__":
    unittest.main()
