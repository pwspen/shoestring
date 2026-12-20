import contextlib
import io
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from robot import main
from robot.robots import arm, leader, replay
from tests.robots.leader_test import calibration, sample


class ReplayTest(unittest.TestCase):
    def test_record_once_resample_and_hold(self):
        with (
            tempfile.TemporaryDirectory() as tmp,
            contextlib.redirect_stdout(io.StringIO()),
        ):
            path = Path(tmp) / "recording.jsonl"
            servo = Path(tmp) / "leader.json"
            servo.write_text("servo calibration")
            with mock.patch.object(leader, "SO101Leader") as create:
                dev = create.return_value
                dev.calibration = calibration()
                dev.calibration_fpath = servo
                dev.bus.sync_read.side_effect = [sample(), sample(500)]
                with leader.so101_targets(arm.ROBOT, "test", None, record=path) as live:
                    first = live(4.0)
                    last = live(6.0)
                with (
                    self.assertRaises(FileExistsError),
                    leader.so101_targets(arm.ROBOT, "test", None, record=path),
                ):
                    self.fail("would overwrite previous recording")
                self.assertEqual(dev.bus.disconnect.call_count, 2)
            with (
                mock.patch.object(
                    leader, "leader_port", side_effect=AssertionError("USB")
                ),
                leader.so101_targets(arm.ROBOT, None, None, replay=path) as source,
            ):
                self.assertEqual(source(0.0), first)
                source(1.0)
                self.assertEqual(
                    source.pose, leader.leader_pose(sample(250), dev.calibration)
                )
                self.assertEqual(source(9.0), last)
            with leader.so101_targets(
                arm.ROBOT, None, None, replay=path, wrist="direct"
            ) as direct:
                goal = direct(0.0)
                self.assertEqual(goal["wrist_deviation.pos"], 0)
                self.assertNotEqual(first["wrist_deviation.pos"], 0)
                with mock.patch(
                    "robot.robots.manual.time.monotonic", return_value=1.0
                ) as now:
                    direct.manual.update("d", pulse=True)
                    now.return_value = 1.01
                    trimmed = direct(0.0)
                self.assertGreater(trimmed["wrist_deviation.pos"], 0)
            servo.write_text("changed")
            with self.assertRaisesRegex(SystemExit, "mismatch"):
                replay.Replay(path, servo)
            with path.open("a") as stream:
                stream.write("[7, NaN, 1, 2, 3, 4, 5]\n")
            with self.assertRaisesRegex(SystemExit, "invalid sample"):
                replay.Replay(path, None)

    def test_cli_sources_and_mappings(self):
        base = ["--robot", "arm"]
        for options in (
            ["--workspace", "--cartesian"],
            ["--workspace", "--no-leader"],
            ["--wrist", "orientation", "--no-leader"],
            ["--record-leader", "session", "--replay-leader", "session"],
            ["--replay-leader", "session", "--leader-port", "test"],
        ):
            with (
                contextlib.redirect_stderr(io.StringIO()),
                self.assertRaises(SystemExit),
            ):
                main.loop_args("sim", base + options)
        args = main.loop_args(
            "sim", base + ["--workspace", "--replay-leader", "session"]
        )
        self.assertEqual(args.wrist, "orientation")
        self.assertEqual(main.loop_args("sim", ["--wrist", "direct"]).wrist, "direct")
        self.assertTrue(args.workspace and args.leader)
        self.assertEqual(args.replay_leader, Path("session"))
