import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from robot.robots import (
    arm,
    cartesian,
    desk,
    leader,
    so101,
    workspace,
    workspace_profile,
    workspace_view,
)
from robot.robots.replay import Recorder

# Synthetic SO-101 postures expressed in aligned degrees.
FOLDED = (142, 166, -13)
WORKING = (65, 80, -20)
EXTENDED = (0, 0, 0)
POSES = (FOLDED, WORKING, EXTENDED, (90, 0, 0), (*WORKING, 90), (*WORKING, -90))


def pose(lift, elbow, bend, pan=0, roll=0):
    angles = np.radians([pan, lift, elbow, bend, roll])
    return {
        name: float(offset + sign * v)
        for (name, (sign, offset)), v in zip(
            so101.LIKE_ARM.items(), angles, strict=True
        )
    } | {"gripper": 0 if arm.ARM.integrated else so101.TRIGGER_OPEN / 2}


class WorkspaceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            so101.model()
        except OSError as error:
            raise unittest.SkipTest(str(error)) from error
        cls.handle = workspace_profile.Handle(
            desk.Plane(np.array([0.0, 0.0, 1.0]), 0.0)
        )
        cls.profile = workspace_profile.Profile(
            *(cls.handle.measure(pose(*p)) for p in POSES)
        )

    def setUp(self):
        self.mapper = workspace.Workspace(self.handle, self.profile)

    def command(self, p):
        goal = self.mapper.targets(p, leader.arm_targets(arm.ROBOT, p))
        self.assertEqual(goal, arm.limit_targets(goal))
        self.assertEqual(goal["wrist_deviation.pos"], 0)
        return goal

    def test_round_trip_through_fold_limit_and_extension(self):
        def sweep(a, b):
            return np.array(
                [list(self.command(pose(*p)).values()) for p in np.linspace(a, b, 101)]
            )

        for start, end in [(FOLDED, WORKING), (WORKING, EXTENDED)]:
            forward = sweep(start, end)
            reverse = sweep(end, start)
            for path in [forward, reverse]:
                self.assertLess(abs(np.diff(path, axis=0)).max(), 3.0)
            np.testing.assert_allclose(forward, reverse[::-1], atol=1.2)
        for roll in (0, 90, -120):
            q = self.command(pose(*FOLDED, roll=roll))
            self.assertAlmostEqual(q["elbow_flex.pos"], arm.ARM.stops.hand_guide[0])
            self.assertAlmostEqual(q["forearm_roll.pos"], 0)
            self.assertIn("fold limit", self.mapper.limits)
            self.assertAlmostEqual(q["wrist_flex.pos"], -arm.ARM.tripod.tilt)
            self.assertAlmostEqual(self.mapper.requested[2], arm.ARM.frame.pan_rise)
        q = self.command(pose(*EXTENDED))
        if arm.ARM.split.enabled:
            self.assertAlmostEqual(q["shoulder_lift.pos"], 0)
            self.assertAlmostEqual(
                self.mapper.mapping.outer,
                cartesian.UPPER
                + np.hypot(cartesian.LOWER, cartesian.HUB)
                + cartesian.Grip(0, workspace.CLOSED).mid[0],
            )
        else:
            self.assertAlmostEqual(q["elbow_flex.pos"], 18)
        self.assertAlmostEqual(self.mapper.requested[0], self.mapper.mapping.outer)

    def test_horizontal_sweep_preserves_radius_and_hits_both_limits(self):
        radii = []
        pans = []
        for pan in np.linspace(-90, 90, 9):
            goal = self.command(pose(*WORKING, pan=pan))
            pans.append(goal["shoulder_pan.pos"])
            radii.append(np.linalg.norm(self.mapper.requested[:2]))
        np.testing.assert_allclose(radii, radii[0], atol=1e-5)
        np.testing.assert_allclose(pans, np.linspace(-144, 144, 9), atol=1e-6)

    def test_desk_and_high_references(self):
        self.command(pose(90, 0, 0))
        self.assertAlmostEqual(
            self.mapper.requested[2],
            cartesian.SHOULDER + 0.85 * self.mapper.mapping.outer,
        )
        for roll in (0, 30, 90):
            for elbow in range(63, 58, -1):
                self.command(pose(45, elbow, -80, roll=roll))
                pos, _ = cartesian.Grip(0.0, workspace.CLOSED).forward(
                    np.r_[0.0, self.mapper.previous]
                )
                z = cartesian.TOP + max(0.0, self.mapper.clearance)
                self.assertAlmostEqual(self.mapper.requested[2], z, places=6)
                self.assertAlmostEqual(pos[2], z, delta=0.0003)

    def test_jacobian_matches_rolled_hand(self):
        q = np.radians([10, 40, 70, -12, 30])
        grip = cartesian.Grip(0.0, [0.2] * 3)
        pos, jac = grip.forward(q)

        def fixed(roll):
            return cartesian.Grip(roll, [0.2] * 3).forward(q[:4])[0]

        np.testing.assert_allclose(pos, fixed(q[-1]), atol=1e-9)
        for k, step in enumerate(np.eye(5) * 1e-6):
            observed = (grip.forward(q + step)[0] - grip.forward(q - step)[0]) / 2e-6
            np.testing.assert_allclose(jac[:, k], observed, atol=1e-8)

    def test_teach_save_and_replay_without_usb_or_stepping_physics(self):
        with (
            tempfile.TemporaryDirectory() as tmp,
            mock.patch.object(Path, "home", return_value=Path(tmp)),
            mock.patch.object(leader, "HF_LEROBOT_CALIBRATION", Path(tmp)),
            mock.patch.object(leader, "leader_port", side_effect=AssertionError("USB")),
            mock.patch("builtins.input") as prompt,
            contextlib.redirect_stdout(io.StringIO()),
        ):
            calibration = (
                Path(tmp)
                / leader.TELEOPERATORS
                / leader.SO101Leader.name
                / "bench.json"
            )
            calibration.parent.mkdir(parents=True)
            calibration.write_text("servo data")
            plane = desk.desk_path(calibration)
            plane.parent.mkdir(parents=True)
            plane.write_text(
                json.dumps(
                    {
                        "normal": [0, 0, 1],
                        "offset": 0,
                        "servo": desk.fingerprint(calibration),
                        "model": so101.URDF,
                    }
                )
            )
            workspace_profile.calibrate(
                calibration, iter(pose(*p) for p in POSES).__next__
            )
            self.assertEqual(prompt.call_count, 6)
            with self.assertRaises(SystemExit):
                workspace_profile.calibrate(calibration, lambda: pose(*WORKING))
            self.assertEqual(workspace_profile.load(calibration), self.profile)
            recording = Path(tmp) / "session.jsonl"
            with recording.open("x") as stream:
                writer = Recorder(stream, calibration)
                writer.add(0.0, pose(*WORKING))
                writer.add(0.5, pose(*FOLDED))
            for flags in ({}, {"cartesian": True}, {"workspace": True}):
                with leader.so101_targets(
                    arm.ROBOT, None, "bench", replay=recording, **flags
                ) as source:
                    first = source(0.0)
                    with mock.patch(
                        "robot.robots.manual.time.monotonic", return_value=1.0
                    ) as now:
                        source.manual.update("ed", pulse=True)
                        now.return_value = 1.01
                        trimmed = source(0.0)
                    self.assertAlmostEqual(
                        trimmed["forearm_roll.pos"],
                        first["forearm_roll.pos"] + (0 if arm.ARM.integrated else 1.35),
                        places=3,
                    )
                    self.assertGreater(
                        trimmed["wrist_deviation.pos"], first["wrist_deviation.pos"]
                    )
                    source.manual.update("0")
                    last = source(1.0)
                    self.assertNotEqual(first, last)
                    if flags.get("workspace"):
                        self.assertAlmostEqual(
                            last["elbow_flex.pos"], arm.ARM.stops.hand_guide[0]
                        )
                        self.check_view(source, last)
            plane.write_text("{}")
            with self.assertRaisesRegex(SystemExit, "desk calibration changed"):
                workspace_profile.load(calibration)

    def check_view(self, source, goal):
        sim = arm.ArmSim(
            arm.ROBOT, targets=source, solver="kinematic", viewer=mock.Mock()
        )
        sim.send(goal)
        sim.step(0.02)
        sim.overlays.tip_trail = True
        view = sim.workspace_view
        actual = view.achieved(sim.state.body_q.numpy())
        np.testing.assert_allclose(actual, source.cartesian.requested, atol=1e-5)
        with (
            mock.patch.object(workspace_view.rr, "log") as log,
            mock.patch.object(workspace_view, "due", return_value=True),
        ):
            for t in [0.0, 0.02]:
                view.frame(t, sim.state.body_q.numpy(), True)
            paths = {call.args[0] for call in log.call_args_list}
            for name in (
                "tracking",
                "range",
                "error",
                "trails/requested",
                "trails/actual",
            ):
                self.assertIn(f"/model/workspace/{name}", paths)
