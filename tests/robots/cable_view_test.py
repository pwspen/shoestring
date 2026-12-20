import unittest
from unittest.mock import Mock, patch

import numpy as np

from robot.arm import bowden, tripod
from robot.robots.arm import ARM, ROBOT, ArmSim
from robot.robots.cable_view import WRIST
from robot.robots.robot import point


class CableViewTest(unittest.TestCase):
    def test_static_runs_and_moving_spans_meet_without_live_solves(self):
        viewer = Mock()
        bus = ArmSim(ROBOT, solver="kinematic", viewer=viewer)
        draw = viewer.add_overlay.call_args.args[0]
        centre = {f"{joint.name}.pos": joint.centre for joint in ROBOT.joints}
        names = [name.split("/")[-1] for name in bus.model.body_label]
        balls = tripod.route(ARM, 0, 0).end
        with (
            patch.object(bowden, "loop", side_effect=AssertionError),
            patch.object(tripod, "route", side_effect=AssertionError),
            patch("rerun.log") as log,
        ):
            draw(bus.state, True)
            static = {
                call.args[0]: call.args[1]
                for call in log.call_args_list
                if call.kwargs.get("static")
            }
            feeds = static["/model/bodies/forearm/tendons"].strips.as_arrow_array()
            tails = static["/model/bodies/hand/tendons"].strips.as_arrow_array()
            starts = np.array([path[-1] for path in feeds.to_pylist()])
            sockets = np.array([path[0] for path in tails.to_pylist()])
            self.assertEqual(len(static[WRIST].colors.as_arrow_array()), 6)
            lime = int(ARM.materials["tendon"].color[1:] + "ff", 16)
            colors = static[WRIST].colors.as_arrow_array().to_pylist()
            self.assertEqual(colors[:3], [lime] * 3)
            self.assertNotIn(lime, colors[3:])
            for body in ("forearm", "hand"):
                runs = static[f"/model/bodies/{body}/tendons"]
                self.assertEqual(runs.colors.as_arrow_array().to_pylist(), [lime])
            for pitch, side in [(-80, 0), (80, 0), (0, -30), (0, 30), (40, 15)]:
                bus.send(
                    centre | {"wrist_flex.pos": pitch, "wrist_deviation.pos": side}
                )
                bus.pose()
                log.reset_mock()
                draw(bus.state, False)
                draw(bus.state, False)  # no resend while still
                log.assert_called_once()
                path, lines = log.call_args.args
                self.assertEqual(path, WRIST)
                spans = np.array(lines.strips.as_arrow_array().to_pylist())
                np.testing.assert_allclose(spans[:, 0], starts, atol=1e-7)
                bodies = bus.state.body_q.numpy()
                forearm = bodies[names.index("forearm")]
                hand = bodies[names.index("hand")]
                np.testing.assert_allclose(
                    point(forearm, spans[3:, -1]), point(hand, sockets), atol=1e-6
                )
                np.testing.assert_allclose(
                    point(forearm, spans[:3, -2]),
                    point(hand, balls),
                    atol=1e-6,
                )
            log.reset_mock()
            draw(bus.state, True)
            self.assertEqual(log.call_count, 4)
