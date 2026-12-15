import math
import unittest
from unittest import mock

from robot import readouts


class ReadoutsTest(unittest.TestCase):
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
        with (
            mock.patch.object(readouts, "rr") as rr,
            mock.patch.object(readouts, "time") as clock,
        ):
            clock.perf_counter.side_effect = [1.0, 1.0 + readouts.INTERVAL / 2]
            shown = readouts.Readouts()
            shown.show({"joints": joints, "settings": {"load_limit": 80}})
            paths = [c.args[0] for c in rr.log.call_args_list]
            self.assertNotIn("usage", paths)
            self.assertNotIn("load_limit", paths)
            self.assertIn("readings/current", paths)
            self.assertEqual(paths.count("events"), 1)
            rr.Scalars.assert_called_once()
            current = rr.Scalars.call_args.args[0]
            self.assertTrue(math.isnan(current[1]))
            self.assertEqual(current[0], 5.0)
            rr.log.reset_mock()
            shown.show({"joints": joints, "settings": {}})  # within INTERVAL
            rr.log.assert_not_called()

    def test_only_motor_load_is_plotted(self) -> None:
        with mock.patch.object(
            readouts.rrb, "TimeSeriesView", wraps=readouts.rrb.TimeSeriesView
        ) as plot:
            readouts.blueprint()
        plot.assert_called_once_with(name="Load (N·m)", contents="/motor_load")


if __name__ == "__main__":
    unittest.main()
