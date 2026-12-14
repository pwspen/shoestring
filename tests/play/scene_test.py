# pyright: reportOptionalMemberAccess=false, reportArgumentType=false
import math
import unittest

import newton
import numpy as np

from robot.play import scene
from robot.play.scene import Scene, point
from robot.robots import arm

COLLIDE = int(newton.ShapeFlags.COLLIDE_SHAPES)


def built(lift: float | None = None) -> tuple[Scene, newton.Model, newton.State]:
    """The arm and its playground on the CPU, posed and settled."""
    play = Scene(arm.PLAY)
    model = arm.model(0.0, False, "cpu", play.build)
    state = model.state()
    if lift is not None:
        q = state.joint_q.numpy()
        q[arm.ARM.index["shoulder_lift"]] = math.radians(lift)
        state.joint_q.assign(q)
    newton.eval_fk(model, state.joint_q, state.joint_qd, state)
    play.settle(model, state)
    return play, model, state


class BuildTest(unittest.TestCase):
    def test_only_the_named_bodies_hit_the_props(self) -> None:
        play, model, _ = built()
        names = [label.split("/")[-1] for label in model.body_label]
        flags, groups = model.shape_flags.numpy(), model.shape_collision_group.numpy()
        bodies = model.shape_body.numpy()
        solid = {i for i, body in enumerate(bodies) if body >= 0 and flags[i] & COLLIDE}
        hitting = {names[bodies[i]] for i in solid}
        props = {"tetherball", "ball", *(f"block{i}" for i in range(8))}
        self.assertEqual(hitting, set(arm.PLAY.collide) | props)
        for i in solid:
            # The robot's parts sit in one negative group: never each other.
            expected = -1 if names[bodies[i]] in arm.PLAY.collide else 1
            self.assertEqual(groups[i], expected, names[bodies[i]])
        self.assertEqual(len(play.blocks), len(scene.TOWERS) * scene.STOREYS)
        # The tetherball swings through the arm rather than tangle on it.
        ball = int(np.flatnonzero(bodies == play.tetherball)[0])
        pairs = set(model.shape_collision_filter_pairs)
        for i in solid:
            if names[bodies[i]] in arm.PLAY.collide:
                self.assertIn((min(i, ball), max(i, ball)), pairs)

    def test_the_robots_own_joints_come_first(self) -> None:
        _, model, _ = built()
        names = [label.split("/")[-1] for label in model.joint_label]
        self.assertEqual(
            names[: len(arm.ROBOT.joints)], [j.name for j in arm.ROBOT.joints]
        )
        q = model.joint_q.numpy()
        for i, joint in enumerate(arm.ROBOT.joints):  # still at the range centres
            self.assertAlmostEqual(joint.to_units(q[i]), joint.centre, places=3)


class SettleTest(unittest.TestCase):
    def test_tetherball_rests_on_the_table_under_a_low_hand(self) -> None:
        play, _, state = built()
        knot = play.knot_at(state.body_q.numpy())
        self.assertTrue(play.over_table(knot))
        self.assertLess(knot[2] - scene.STRING, play.top)
        at = state.body_q.numpy()[play.tetherball, :3]
        np.testing.assert_allclose(
            at, [knot[0], knot[1], play.top + scene.TETHERBALL], atol=1e-5
        )

    def test_tetherball_hangs_under_a_high_hand(self) -> None:
        play, _, state = built(lift=60.0)
        knot = play.knot_at(state.body_q.numpy())
        at = state.body_q.numpy()[play.tetherball, :3]
        np.testing.assert_allclose(at, knot - [0, 0, scene.STRING], atol=1e-5)


class StringTest(unittest.TestCase):
    def pulled(self, stretch: float) -> tuple[Scene, np.ndarray, np.ndarray]:
        """Each body's force from the string with the ball `stretch` m past
        its length straight under the knot, and the hand's lever to the knot."""
        play, model, state = built(lift=60.0)
        body_q = state.body_q.numpy()
        knot = play.knot_at(body_q)
        body_q[play.tetherball, :3] = knot - [0, 0, scene.STRING + stretch]
        state.body_q.assign(body_q)
        state.clear_forces()
        play.forces(model, state)
        hub = point(body_q[play.hand], model.body_com.numpy()[play.hand])
        return play, state.body_f.numpy(), knot - hub

    def test_pulls_the_ball_up_and_the_hand_down_when_taut(self) -> None:
        play, body_f, lever = self.pulled(0.01)
        tension = scene.STIFFNESS * 0.01
        down = np.array([0, 0, -tension])
        np.testing.assert_allclose(
            body_f[play.tetherball], [*-down, 0, 0, 0], atol=1e-3
        )
        # The hand feels it at the knot, not at its centre of mass.
        np.testing.assert_allclose(
            body_f[play.hand], [*down, *np.cross(lever, down)], atol=1e-3
        )

    def test_goes_slack(self) -> None:
        play, body_f, _ = self.pulled(-0.01)
        np.testing.assert_allclose(body_f[play.tetherball], 0.0)
        np.testing.assert_allclose(body_f[play.hand], 0.0)


class ScoreTest(unittest.TestCase):
    def test_counts_blocks_below_the_table_top(self) -> None:
        play, _, state = built()
        body_q = state.body_q.numpy()
        self.assertEqual(play.knocked(body_q), 0)
        for block in play.blocks[:2]:
            body_q[block, 2] = arm.PLAY.floor + scene.BLOCK / 2
        self.assertEqual(play.knocked(body_q), 2)

    def test_targets_keep_clear_of_the_furniture(self) -> None:
        play, _, _ = built()
        x, y, top = arm.PLAY.table
        tower = play.towers[0]
        for where, clear in (
            ((x, y, top + 0.02), False),  # on the table
            ((x, y, top - 0.1), False),  # under it
            ((*tower, top + 0.1), False),  # in a tower
            ((*tower, top + 0.5), True),  # well over it
            ((x, y, top + 0.15), True),  # over the table
            ((0.0, 0.0, -0.2), False),  # in the pedestal
            ((-0.6, 0.0, arm.PLAY.floor + 0.01), False),  # on the floor
            ((-0.6, 0.0, -0.3), True),  # behind the robot
        ):
            self.assertEqual(play.clear(np.array(where)), clear, where)


if __name__ == "__main__":
    unittest.main()
