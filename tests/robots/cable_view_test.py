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
            initial = {
                call.args[0]: call.args[1]
                for call in log.call_args_list
                if call.kwargs.get("static") or call.args[0].endswith("/tendons")
            }
            feeds = initial["/model/bodies/forearm/tendons"].strips.as_arrow_array()
            tails = initial["/model/bodies/hand/tendons"].strips.as_arrow_array()
            starts = np.array([path[-1] for path in feeds.to_pylist()])
            sockets = np.array([path[0] for path in tails.to_pylist()])
            self.assertEqual(len(initial[WRIST].colors.as_arrow_array()), 6)
            lime = int(ARM.materials["tendon"].color[1:] + "ff", 16)
            colors = initial[WRIST].colors.as_arrow_array().to_pylist()
            self.assertEqual(colors[:3], [lime] * 3)
            self.assertNotIn(lime, colors[3:])
            for body in ("forearm", "hand"):
                runs = initial[f"/model/bodies/{body}/tendons"]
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
            if ARM.split.enabled:
                bus.send(
                    centre
                    | {
                        "forearm_roll.pos": 60,
                        "wrist_flex.pos": 40,
                        "wrist_deviation.pos": 15,
                    }
                )
                bus.pose()
                q = bus.state.joint_q.numpy().copy()
                self.assertEqual(bus.relative_roll(q), 0)
                q[bus.bank_axis] = np.radians(15)
                bus.state.joint_q.assign(q)
                log.reset_mock()
                draw(bus.state, False)
                moved = dict(c.args for c in log.call_args_list)[
                    "/model/bodies/forearm/tendons"
                ]
                for a, b in zip(
                    feeds.to_pylist(),
                    moved.strips.as_arrow_array().to_pylist(),
                    strict=True,
                ):
                    # Clock the carrier 15 degrees from the parked forearm.
                    if ARM.integrated:
                        radius = np.linalg.norm(a[2][1:])
                        self.assertAlmostEqual(
                            np.linalg.norm(np.subtract(a[2], b[2])),
                            2 * radius * np.sin(np.radians(7.5)),
                            places=6,
                        )
                    else:
                        self.assertGreater(
                            np.linalg.norm(np.subtract(a[2], b[2])), 0.01
                        )
                    np.testing.assert_allclose(a[3:], b[3:])
            log.reset_mock()
            draw(bus.state, True)
            self.assertEqual(log.call_count, 7 if ARM.integrated else 4)
