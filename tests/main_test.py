import contextlib
import io
import os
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

    def test_showcase_is_an_offline_arm_simulation(self):
        args = main.loop_args("sim", ["--showcase"])
        self.assertFalse(args.leader)
        self.assertEqual(args.solver, "kinematic")
        self.assertTrue(main.initial_settings(args).leader_arm)
        for command, flags in [
            ("teleop", []),
            ("sim", ["--leader"]),
            ("sim", ["--replay-leader", "log"]),
            ("sim", ["--robot", "so100"]),
        ]:
            with (
                self.assertRaises(SystemExit),
                contextlib.redirect_stderr(io.StringIO()),
            ):
                main.loop_args(command, ["--showcase", *flags])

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


class ArmSelectionTest(unittest.TestCase):
    def test_sim_and_cad_default_to_trio_with_split_available(self):
        from pathlib import Path

        from robot.arm import spec
        from robot.arm.split import report
        from robot.robots import arm

        self.assertEqual(arm.ARM, spec.active())
        with mock.patch.dict(os.environ):
            os.environ.pop("ROBOT_SPLIT", None)
            design = spec.active()
            self.assertTrue(design.integrated)
            with mock.patch("robot.arm.integrated.export") as export:
                main.cad([])
                export.assert_called_once_with(design, Path("build/arm.glb"))
            os.environ["ROBOT_SPLIT"] = "1"
            design = spec.active()
            self.assertFalse(design.integrated)
            self.assertTrue(design.split.enabled)
            with (
                mock.patch.object(report, "generate") as generate,
                mock.patch.object(main, "build_design") as build,
            ):
                for args, path, skip in (
                    ([], Path("build/arm.json"), False),
                    (
                        ["custom/test.json", "--no-build"],
                        Path("custom/test.json"),
                        True,
                    ),
                ):
                    main.cad(args)
                    generate.assert_called_with(design, path)
                    build.assert_called_with(
                        path, generate.return_value, design.arm.cad_tolerance, skip=skip
                    )
            os.environ["ROBOT_SPLIT"] = "0"
            self.assertFalse(spec.active().split.enabled)


class TeleopTest(unittest.TestCase):
    def test_cad_builds_the_script_unless_told_not_to(self) -> None:
        from pathlib import Path

        from robot.arm import cad

        path, expect = Path("build/arm.json"), {"bodies": 3, "volume_mm3": 1000.0}
        with (
            mock.patch.object(cad, "build", return_value=None) as build,
            contextlib.redirect_stdout(io.StringIO()) as out,
        ):
            main.build_design(path, expect, 0.005, skip=True)
        build.assert_not_called()
        self.assertIn("solidcraft-cli run build/arm.json", out.getvalue())
        with (
            mock.patch.object(cad, "build", return_value=expect) as build,
            contextlib.redirect_stdout(io.StringIO()) as out,
        ):
            main.build_design(path, expect, 0.005, skip=False)
        build.assert_called_once_with(path, expect, 0.005)
        self.assertIn("build/arm.sc: built, 3 bodies", out.getvalue())
        with (
            mock.patch.object(cad, "build", side_effect=cad.BuildError("2 bodies")),
            self.assertRaises(SystemExit) as caught,
        ):
            main.build_design(path, expect, 0.005, skip=False)
        self.assertEqual(str(caught.exception), "2 bodies")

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
