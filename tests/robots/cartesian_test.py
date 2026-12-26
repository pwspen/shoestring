import contextlib
import io
import math
import unittest
from unittest import mock

import numpy as np

from robot import main
from robot.robots import arm, cartesian, desk, leader, so101
from robot.robots.robot import point
from tests.robots.leader_test import calibration

FLAT = desk.Plane(np.array([0.0, 0.0, 1.0]), 0.0)


def sample(
    pan: float, elbow: float, wrist: float, opening: float, roll: float = 0.0
) -> dict[str, int]:
    """Synthetic homed counts with 45 degrees of lift."""
    raw = {}
    for (name, (sign, offset)), degrees in zip(
        so101.LIKE_ARM.items(), (pan, 45, elbow, wrist, roll), strict=True
    ):
        raw[name] = 2047 + round(
            (offset + sign * math.radians(degrees)) * 4095 / math.tau
        )
    return raw | {"gripper": 1000 + round(2000 * opening / so101.TRIGGER_OPEN)}


def pitch(joints):
    return (
        joints["shoulder_lift.pos"]
        - joints["elbow_flex.pos"]
        + joints["wrist_flex.pos"]
    )


class CartesianTest(unittest.TestCase):
    def test_height_gain_monotonic_smooth_and_one_to_one_at_contact(self):
        self.assertEqual(cartesian.height(-0.001), 0.0)
        self.assertEqual(cartesian.height(0.015), 0.015)
        gains = np.diff([cartesian.height(i / 10000) for i in range(2000)]) * 10000
        self.assertAlmostEqual(gains[0], 1.0)
        self.assertAlmostEqual(gains[-1], cartesian.SCALE)
        self.assertGreaterEqual(min(np.diff(gains)), -1e-10)
        self.assertLess(max(np.diff(gains)), 0.004)

    def test_unreachable_targets_respect_all_stops(self):
        grip = cartesian.Grip(1.0, [0.5] * 3)
        seed = np.radians([20.0, 30.0, 80.0, 0.0])
        for target in ([3.0, 0.2, -0.35], [0.0, 0.0, -0.35], [-2.0, 0.0, 1.8]):
            result = cartesian.solve(grip, np.array(target), seed, seed)
            self.assertTrue(np.all(result >= cartesian.BOUNDS[:, 0]))
            self.assertTrue(np.all(result <= cartesian.BOUNDS[:, 1]))
            self.assertGreaterEqual(result[1] - result[2], cartesian.STOP - 1e-10)
            self.assertLess(
                np.linalg.norm(grip.forward(result)[0] - target),
                np.linalg.norm(grip.forward(seed)[0] - target),
            )

    def test_cli_and_kinematic_playground_follow_measured_clearance(self):
        args = main.loop_args(
            "sim",
            [
                "--robot",
                "arm",
                "--cartesian",
                "--wrist",
                "direct",
                "--play",
                "--leader-port",
                "test",
                "--solver",
                "kinematic",
                "--no-rerun",
            ],
        )
        self.assertTrue(args.leader)
        self.assertFalse(
            main.loop_args("sim", ["--robot", "arm", "--leader"]).cartesian
        )
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            main.loop_args("sim", ["--robot", "so100", "--cartesian"])
        try:
            so101.model()
        except OSError as error:
            self.skipTest(str(error))

        def loop(bus, read, send, args, show, configure_overlays):
            configure_overlays(main.initial_settings(args))
            play = bus.play
            previous = None
            # Approach the desk, then touch across the workspace at two pitches
            # with the trigger squeezed and released.
            samples = [sample(0, el, -60, 0.45) for el in range(25, 66)]
            approach = len(samples)
            samples += [
                sample(pan, el, wrist, opening)
                for pan in (-20, 20)
                for el, wrist, opening in [
                    (63, -80, 0.0),
                    (63, -80, so101.TRIGGER_OPEN),
                    (72.4, -30, 0.0),
                    (72.4, -30, so101.TRIGGER_OPEN),
                ]
            ]
            # Hold the handle at the table and release the trigger.
            trigger_start = len(samples)
            samples.extend(
                sample(10, 63.5, -60, opening)
                for opening in np.linspace(0, so101.TRIGGER_OPEN, 11)
            )
            contact_end = len(samples)
            samples.extend(sample(10, 46, -60, 0.65, roll) for roll in (-45, 45, 90))
            for i, raw in enumerate(samples):
                dev.bus.sync_read.return_value = raw
                _, goal = read()
                send(goal)
                # The actual simulated height only changes on the next read.
                read()
                values = play.scalars()
                handle, surface = play.cartesian.kin.grip(
                    leader.leader_pose(raw, dev.calibration)
                )
                gap = surface[:, 2].min()
                self.assertAlmostEqual(values["play/leader_mm"], gap * 1000, places=3)
                self.assertAlmostEqual(
                    values["play/arm_mm"], cartesian.height(gap) * 1000, delta=0.2
                )
                if approach <= i < contact_end:
                    self.assertLess(abs(values["play/leader_mm"]), 1.0)
                actual = (
                    np.mean(
                        [point(play.body_q[i], at) for i, at in play.overlays.others],
                        axis=0,
                    )
                    + play.tip_at(play.body_q)
                ) / 2
                np.testing.assert_allclose(
                    actual[:2], handle[:2] * cartesian.SCALE, atol=0.001
                )
                if i == trigger_start:
                    closed = actual[:2].copy()
                if trigger_start <= i < contact_end:
                    self.assertLess(np.linalg.norm(actual[:2] - closed), 0.0003)
                    self.assertAlmostEqual(
                        goal["thumb.pos"],
                        leader.arm_targets(arm.ROBOT, play.leader.pose)["thumb.pos"]
                        if arm.ARM.integrated
                        else [-45, -27, -9, 0, 0, 0, 10, 20, 30, 40, 50][
                            i - trigger_start
                        ],
                    )
                direct = leader.arm_targets(arm.ROBOT, play.leader.pose)
                for name in ("forearm_roll", "wrist_deviation", *arm.PORTS):
                    self.assertEqual(goal[name + ".pos"], direct[name + ".pos"])
                # Either the wrist or the crank can run out of travel first.
                if abs(pitch(goal) - pitch(direct)) > 0.5:
                    crank = goal["shoulder_lift.pos"] - goal["elbow_flex.pos"]
                    self.assertAlmostEqual(
                        min(
                            arm.ARM.tripod.tilt - abs(goal["wrist_flex.pos"]),
                            crank - math.degrees(cartesian.STOP),
                        ),
                        0,
                        places=4,
                    )
                q = np.array(list(goal.values()))
                if previous is not None and i < approach:
                    self.assertLess(np.max(abs(q - previous)), 3.0)
                previous = q
            self.assertEqual(dev.bus.sync_read.call_count, 2 * len(samples))

        with (
            mock.patch.object(leader, "SO101Leader") as create,
            mock.patch.object(main, "control_loop", loop),
            mock.patch.object(desk, "load", return_value=FLAT),
        ):
            dev = create.return_value
            dev.calibration = calibration()
            main.sim(args)
