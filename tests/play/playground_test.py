# pyright: reportOptionalMemberAccess=false
import unittest
from unittest import mock

import numpy as np

from robot.play import scene
from robot.play.games import RADIUS
from robot.play.playground import FAST, SCALE, SPACING, Playground, speed_colour
from robot.robots import arm
from robot.robots.arm import ArmSim

CENTRE = {f"{j.name}.pos": j.centre for j in arm.ROBOT.joints}
# The forearm low over the table, sweeping through a tower as it pans.
LOW = dict(
    CENTRE,
    **{"shoulder_lift.pos": 10.0, "elbow_flex.pos": 60.0, "wrist_flex.pos": 30.0},
)


def bus(solver: str, seed: int = 1) -> ArmSim:
    play = Playground(arm.ROBOT, seed=seed)
    return ArmSim(arm.ROBOT, targets=lambda t: CENTRE, solver=solver, play=play)


def run(sim: ArmSim, goal: dict[str, float], seconds: float) -> None:
    sim.send(goal)
    for _ in range(int(seconds / sim.dt)):
        sim.step()
    assert sim.play
    sim.play.update(sim.time, sim.state.body_q.numpy())


class PlaygroundTest(unittest.TestCase):
    def test_refuses_a_robot_without_one(self) -> None:
        from robot.robots import so100

        with self.assertRaises(ValueError):
            Playground(so100.ROBOT)

    def test_targets_are_clear_spaced_and_in_reach(self) -> None:
        sim = bus("kinematic")
        play = sim.play
        assert play and play.targets
        last = play.targets.at
        for _ in range(10):
            at = play.sample(last)
            self.assertTrue(play.scene.clear(at), at)
            self.assertGreaterEqual(np.linalg.norm(at - last), SPACING)
            self.assertLess(
                np.linalg.norm(at - [0, 0, arm.ARM.arm.shoulder_height]), 1.3
            )
            last = at

    def test_touching_a_target_scores_it(self) -> None:
        sim = bus("kinematic")
        play = sim.play
        assert play and play.targets
        body_q = sim.state.body_q.numpy()
        play.update(0.0, body_q)
        self.assertEqual(play.scalars()["play/targets"], 0)
        # Bring the target to the fingertip rather than the arm to the target.
        play.targets.at = play.tip_at(body_q) + [RADIUS / 2, 0, 0]
        play.update(1.5, body_q)
        self.assertEqual(play.scalars()["play/targets"], 1)
        self.assertEqual(play.scalars()["play/seconds"], 1.5)
        self.assertEqual(play.notes, ["Target 1 in 1.5 s"])

    def test_speed_runs_blue_to_red_on_a_fixed_scale(self) -> None:
        self.assertEqual(speed_colour(0.0), SCALE[0])
        self.assertEqual(speed_colour(FAST / 2), SCALE[1])
        self.assertEqual(speed_colour(FAST), SCALE[-1])
        self.assertEqual(speed_colour(10 * FAST), SCALE[-1])
        r, g, _ = speed_colour(FAST * 0.75)  # between yellow and red
        self.assertEqual(r, round((SCALE[1][0] + SCALE[2][0]) / 2))
        self.assertEqual(g, round((SCALE[1][1] + SCALE[2][1]) / 2))

    def test_labels_the_fingertip_with_its_speed(self) -> None:
        sim = bus("kinematic")
        play = sim.play
        assert play
        body_q = sim.state.body_q.numpy()
        play.update(0.0, body_q)
        moved = body_q.copy()
        moved[play.tip, 0] += 0.2  # 0.2 m in 0.1 s
        play.update(0.1, moved)
        self.assertAlmostEqual(play.scalars()["play/speed"], 2.0, places=4)
        self.assertAlmostEqual(play.scalars()["play/fastest"], 2.0, places=4)
        with mock.patch("robot.play.playground.rr.log") as log:
            play.draw()
        tip = next(
            c.args[1] for c in log.call_args_list if c.args[0] == "/model/play/tip"
        )
        self.assertEqual(tip.labels.as_arrow_array().to_pylist(), ["2.0 m/s · max 2.0"])

    def test_draws_into_the_frame(self) -> None:
        sim = bus("kinematic")
        play = sim.play
        assert play
        play.notes = ["hello"]
        body_q = sim.state.body_q.numpy()
        play.update(0.0, body_q)
        play.update(0.1, body_q)
        with mock.patch("robot.play.playground.rr.log") as log:
            play.draw()
            play.draw()  # too soon: only the notes would go
        paths = [call.args[0] for call in log.call_args_list]
        self.assertEqual(
            paths,
            [
                "events",
                "/model/play/trail",
                "/model/play/tip",
                "/model/play/target",
                "/model/play/string",
            ],
        )
        self.assertEqual(play.notes, [])

    def test_props_stay_put_without_dynamics(self) -> None:
        sim = bus("kinematic")
        before = sim.state.body_q.numpy()
        sim.send(LOW)
        sim.read()
        after = sim.state.body_q.numpy()
        np.testing.assert_allclose(
            after[sim.play.scene.blocks], before[sim.play.scene.blocks]
        )
        self.assertIsNone(sim.pipeline)

    def test_string_holds_the_tetherball_up(self) -> None:
        sim = bus("featherstone")
        run(sim, dict(CENTRE, **{"shoulder_lift.pos": 60.0}), 1.5)
        play = sim.play
        assert play
        body_q = sim.state.body_q.numpy()
        span = np.linalg.norm(
            body_q[play.scene.tetherball, :3] - play.scene.knot_at(body_q)
        )
        self.assertAlmostEqual(span, scene.STRING, delta=0.02)

    def test_sweeping_through_a_tower_knocks_it_off_the_table(self) -> None:
        # LOX, the arm's default, with Kamino's hard contacts.
        sim = bus("lox")
        run(sim, dict(LOW, **{"shoulder_pan.pos": -5.0}), 1.0)
        play = sim.play
        assert play
        self.assertEqual(play.knocked, 0)  # between the towers
        run(sim, dict(LOW, **{"shoulder_pan.pos": 45.0}), 1.5)
        self.assertGreater(play.knocked, 0)
        self.assertIn("blocks off the table", play.notes[-1])
        self.assertFalse(np.isnan(sim.state.body_q.numpy()).any())


if __name__ == "__main__":
    unittest.main()
