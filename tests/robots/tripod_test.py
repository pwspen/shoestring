import unittest

import numpy as np

from robot import main, robots
from robot.robots import arm


class TripodSimTest(unittest.TestCase):
    def test_independent_motion_with_capstans(self):
        args = main.loop_args("sim", ["--no-leader"])
        self.assertFalse(args.leader)
        robot = robots.load(args.robot)
        bus = robot.sim(robot, solver="kinematic")
        positions = bus.positions()
        self.assertNotIn("gripper.pos", positions)
        goal = positions | {
            "pair.pos": 0,
            **({} if arm.ARM.integrated else {"splay.pos": 0}),
            "wrist_deviation.pos": 10,
        }
        bus.send(goal)
        bus.step()
        values = bus.positions()
        for key in goal:
            self.assertAlmostEqual(values[key], goal[key], places=4)
        lines = bus.scalars()
        self.assertEqual(
            sum(k.startswith("encoder_deg/") for k in lines),
            2 + len(arm.PORTS) + int("bank_roll" in bus.dof),
        )
        for joint in (*arm.PORTS, "wrist_flex", "wrist_deviation"):
            self.assertAlmostEqual(
                lines["encoder_deg/" + joint], values[joint + ".pos"], places=4
            )
        lines = bus.tendon_estimates()
        if arm.ARM.integrated:
            self.assertNotIn("closing_upstream_N/pair", lines)
            self.assertAlmostEqual(
                lines["takeup_mm/pair"],
                1000 * arm.ARM.ribbed.pitch * arm.ARM.ribbed.s.hi,
            )
        else:
            self.assertGreater(lines["closing_upstream_N/pair"], 0)
            self.assertGreater(lines["drum_mm/pair"], lines["takeup_mm/pair"])
            self.assertEqual(sum(k.startswith("drum_mm/") for k in lines), 6)
        self.assertEqual(sum(name.startswith("takeup_mm/") for name in lines), 6)
        self.assertGreater(lines["takeup_mm/pair"], lines["takeup_mm/thumb"])
        self.assertAlmostEqual(lines["takeup_mm/splay"], 0, places=5)
        q = bus.state.joint_q.numpy()
        np.testing.assert_allclose(
            bus._angles(q)[1],
            q[bus.dof["shoulder_lift"]] - q[bus.dof["elbow_flex"]],
            atol=1e-6,
        )
