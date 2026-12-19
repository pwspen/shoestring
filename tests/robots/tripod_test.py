import unittest

import numpy as np

from robot import main, robots


class TripodSimTest(unittest.TestCase):
    def test_independent_motion_with_closed_rods(self):
        args = main.loop_args("sim", ["--no-leader"])
        self.assertFalse(args.leader)
        robot = robots.load(args.robot)
        bus = robot.sim(robot, solver="kinematic")
        positions = bus.positions()
        self.assertNotIn("gripper.pos", positions)
        goal = positions | {
            "index.pos": 0,
            "middle.pos": 50,
            "wrist_deviation.pos": 10,
        }
        bus.send(goal)
        bus.step()
        values = bus.positions()
        for key in ("index.pos", "middle.pos", "thumb.pos", "wrist_deviation.pos"):
            self.assertAlmostEqual(values[key], goal[key], places=4)
        lines = bus.scalars()
        self.assertEqual(sum(k.startswith("encoder_deg/") for k in lines), 5)
        for joint in ("index", "middle", "thumb", "wrist_flex", "wrist_deviation"):
            self.assertAlmostEqual(
                lines["encoder_deg/" + joint], values[joint + ".pos"], places=4
            )
        lines = bus.tendon_estimates()
        self.assertGreater(lines["closing_upstream_N/index"], 0)
        self.assertGreater(lines["drum_mm/index"], lines["takeup_mm/index"])
        self.assertEqual(sum(k.startswith("drum_mm/") for k in lines), 6)
        self.assertEqual(sum(name.startswith("takeup_mm/") for name in lines), 6)
        self.assertGreater(lines["takeup_mm/index"], lines["takeup_mm/thumb"])
        self.assertAlmostEqual(lines["takeup_mm/middle"], 0, places=5)
        q = bus.state.joint_q.numpy()
        np.testing.assert_allclose(
            q[bus.dof["elbow_flex_crank"]],
            q[bus.dof["shoulder_lift"]] - q[bus.dof["elbow_flex"]],
            atol=1e-6,
        )
