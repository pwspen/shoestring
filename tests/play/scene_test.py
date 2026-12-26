# pyright: reportOptionalMemberAccess=false, reportArgumentType=false
import unittest

import newton
import numpy as np

from robot.play import scene
from robot.play.scene import Scene
from robot.robots import arm

COLLIDE = int(newton.ShapeFlags.COLLIDE_SHAPES)


def built() -> tuple[Scene, newton.Model, newton.State]:
    """The arm and its playground on the CPU, posed."""
    play = Scene(arm.PLAY)
    model = arm.model(0.0, False, "cpu", play.build)
    state = model.state()
    newton.eval_fk(model, state.joint_q, state.joint_qd, state)
    return play, model, state


class BuildTest(unittest.TestCase):
    def test_only_the_named_bodies_hit_the_props(self) -> None:
        play, model, _ = built()
        names = [label.split("/")[-1] for label in model.body_label]
        flags, groups = model.shape_flags.numpy(), model.shape_collision_group.numpy()
        bodies = model.shape_body.numpy()
        solid = {i for i, body in enumerate(bodies) if body >= 0 and flags[i] & COLLIDE}
        hitting = {names[bodies[i]] for i in solid}
        props = {"ball", *(f"block{i}" for i in range(8))}
        self.assertEqual(hitting, set(arm.PLAY.collide) | props)
        for i in solid:
            # The robot's parts sit in one negative group: never each other.
            expected = -1 if names[bodies[i]] in arm.PLAY.collide else 1
            self.assertEqual(groups[i], expected, names[bodies[i]])
        self.assertEqual(len(play.blocks), len(scene.TOWERS) * scene.STOREYS)

    def test_block_fits_between_open_fingers_and_hits_either_face(self):
        play, model, state = built()
        q = state.joint_q.numpy()
        q[: len(arm.ROBOT.joints)] = 0
        for name, value in zip(
            arm.HAND_AXES,
            np.radians([20, 20])
            if arm.ARM.integrated
            else arm.grasp.Drive(arm.ARM).pose(*np.radians([20, 20, 0])),
            strict=True,
        ):
            q[model.joint_label.index(name)] = value
        state.joint_q.assign(q)
        newton.eval_fk(model, state.joint_q, state.joint_qd, state)
        # Count actual intersections only, without the solver's contact margin.
        model.shape_gap.zero_()
        pipeline = newton.CollisionPipeline(model)
        contacts = pipeline.contacts()
        bodies = model.shape_body.numpy()
        poses = state.body_q.numpy()
        centre = poses[model.body_label.index("hand"), :3] + [
            arm.ARM.fingers.station,
            0,
            0,
        ]
        block = play.blocks[0]
        for shift, expected in [
            (0, set()),
            (-0.004, {"pair"} if arm.ARM.integrated else {"index", "middle"}),
            (0.004, {"thumb"}),
        ]:
            poses[block, :3] = centre + [0.085, shift, 0]
            state.body_q.assign(poses)
            pipeline.collide(state, contacts)
            n = contacts.rigid_contact_count.numpy()[0]
            pairs = zip(
                contacts.rigid_contact_shape0.numpy()[:n],
                contacts.rigid_contact_shape1.numpy()[:n],
            )
            hits = set()
            for a, b in pairs:
                if block in (bodies[a], bodies[b]):
                    hits.add(b if bodies[a] == block else a)
            self.assertEqual({model.body_label[bodies[i]] for i in hits}, expected)
            if expected:
                self.assertEqual(
                    ({"fork TPU"} if shift < 0 else {"thumb TPU"})
                    if arm.ARM.integrated
                    else {"tpu"},
                    {model.shape_label[i] for i in hits},
                )

    def test_the_robots_own_joints_come_first(self) -> None:
        _, model, _ = built()
        names = [label.split("/")[-1] for label in model.joint_label]
        self.assertEqual(
            names[: len(arm.ROBOT.joints)], [j.name for j in arm.ROBOT.joints]
        )
        q = model.joint_q.numpy()
        for i, joint in enumerate(arm.ROBOT.joints):  # still at the range centres
            self.assertAlmostEqual(joint.to_units(q[i]), joint.centre, places=3)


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
