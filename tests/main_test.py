import contextlib
import io
import unittest
from unittest import mock

from robot import main


class LoopArgsTest(unittest.TestCase):
    def test_every_loop_command_takes_a_robot(self) -> None:
        for command in ("teleop", "sim"):
            args = main.loop_args(command, ["--robot", "arm", "--no-rerun"])
            self.assertEqual(args.robot, "arm")
            self.assertTrue(args.no_rerun)
        self.assertEqual(main.loop_args("teleop", []).robot, "so100")
        self.assertEqual(main.loop_args("sim", []).robot, "arm")
        with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
            main.loop_args("sim", ["--robot", "toaster"])

    def test_balance_heights_for_the_arm_only(self):
        flags = ["--balance-mm", "170", "200"]
        args = main.loop_args("sim", ["--robot", "arm", *flags])
        self.assertEqual(args.balance_mm, [170, 200])
        with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
            main.loop_args("sim", ["--robot", "so100", *flags])

    def test_leader_overlay_only_for_arm_simulations(self):
        for command, flags, expected in [
            ("sim", ["--robot", "so100"], None),
            ("teleop", ["--robot", "arm"], None),
            ("sim", ["--robot", "arm"], False),
            ("sim", ["--robot", "arm", "--play"], True),
            ("sim", ["--robot", "arm", "--play", "hold"], True),
        ]:
            settings = main.initial_settings(main.loop_args(command, flags)).to_dict()
            self.assertIs(settings.get("leader_arm"), expected)
            self.assertEqual("leader_arm" in settings, expected is not None)

    def test_play_touches_unless_told_to_hold(self) -> None:
        self.assertIsNone(main.loop_args("sim", []).play)
        self.assertEqual(main.loop_args("sim", ["--play"]).play, "touch")
        self.assertEqual(main.loop_args("sim", ["--play", "hold"]).play, "hold")
        with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
            main.loop_args("teleop", ["--play"])  # the hardware has no props


class SimTest(unittest.TestCase):
    def test_refuses_to_play_with_a_robot_without_a_playground(self) -> None:
        args = main.loop_args("sim", ["--robot", "so100", "--play", "--no-rerun"])
        with (
            self.assertRaises(SystemExit) as caught,
            mock.patch.object(main, "open_viewer") as viewer,
        ):
            main.sim(args)
        self.assertIn("no playground", str(caught.exception))
        viewer.assert_not_called()


class TeleopTest(unittest.TestCase):
    def test_refuses_a_robot_without_a_live_driver(self) -> None:
        args = main.loop_args("teleop", ["--robot", "arm", "--no-rerun"])
        with (
            self.assertRaises(SystemExit) as caught,
            mock.patch.object(main, "open_viewer") as viewer,
        ):
            main.teleop(args)
        self.assertIn("no live driver", str(caught.exception))
        viewer.assert_not_called()  # nothing drawn for a run that can't happen


if __name__ == "__main__":
    unittest.main()
