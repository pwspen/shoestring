# pyright: reportOptionalMemberAccess=false, reportArgumentType=false
import math
import unittest
from unittest import mock

import newton
import numpy as np

from robot.play.twin import ROOT, Twin, normals
from robot.robots import arm, so100


def turn(xyzw: np.ndarray, v: np.ndarray) -> np.ndarray:
    u, w = xyzw[:3], xyzw[3]
    t = 2 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def unit(v: np.ndarray) -> np.ndarray:
    return v / np.linalg.norm(v)


def degrees(a: np.ndarray, b: np.ndarray) -> float:
    """The angle between two directions."""
    return math.degrees(math.acos(max(-1.0, min(1.0, float(unit(a) @ unit(b))))))


# The twin's turn onto the arm's +x, as twin.send places it.
FACE = np.array([0.0, 0.0, math.sin(-so100.FACING / 2), math.cos(-so100.FACING / 2)])


class TwinTest(unittest.TestCase):
    def setUp(self) -> None:
        try:
            self.twin = Twin((0.0, 0.0, 0.0))
        except OSError as error:
            self.skipTest(f"no SO-100 model: {error}")
        self.arm = arm.model(0.0, False, "cpu")
        self.arm_state = self.arm.state()

    def arm_pose(self, angles: dict[str, float]) -> list[np.ndarray]:
        """The arm's upper arm, forearm and hand directions and its jaw's
        hinge axis, from its bodies' frames."""
        q = self.arm_state.joint_q.numpy()
        for i, joint in enumerate(arm.ROBOT.joints):
            q[i] = angles[joint.name]
        self.arm_state.joint_q.assign(q)
        s = self.arm_state
        newton.eval_fk(self.arm, s.joint_q, s.joint_qd, s)
        body_q = s.body_q.numpy()
        names = [label.split("/")[-1] for label in self.arm.body_label]
        x, z = np.array([1.0, 0, 0]), np.array([0, 0, 1.0])
        frame = {name: body_q[names.index(name), 3:] for name in names}
        return [
            turn(frame["upper_arm"], x),
            turn(frame["forearm"], x),
            turn(frame["hand"], x),
            turn(frame["hand"], z),
        ]

    def twin_pose(self, body_q: np.ndarray) -> list[np.ndarray]:
        """The same from the SO-100: joint to joint along its bent links, the
        hand along its roll axis, the jaw's hinge axis; turned like the arm."""
        m = self.twin.model
        names = [label.split("/")[-1] for label in m.joint_label]
        child, x_c = m.joint_child.numpy(), m.joint_X_c.numpy()
        axes, dofs = m.joint_axis.numpy(), m.joint_qd_start.numpy()

        def anchor(name: str) -> np.ndarray:
            j = names.index(name)
            xform = body_q[child[j]]
            return xform[:3] + turn(xform[3:], x_c[j][:3])

        def axis(name: str) -> np.ndarray:
            j = names.index(name)
            return turn(body_q[child[j]][3:], turn(x_c[j][3:], axes[dofs[j]]))

        parts = [
            anchor("elbow_flex") - anchor("shoulder_lift"),
            anchor("wrist_flex") - anchor("elbow_flex"),
            -axis("wrist_roll"),  # the URDF's roll axis points back up the arm
            axis("gripper"),
        ]
        return [turn(FACE, v) for v in parts]

    def test_holds_the_arms_shape(self) -> None:
        random = np.random.default_rng(0)
        checked = 0
        while checked < 20:
            angles = {
                j.name: j.to_angle(random.uniform(*j.range)) for j in arm.ROBOT.joints
            }
            angles["forearm_roll"] = 0.0  # the SO-100 has none
            raw = {
                name: sign * angles[name] + offset
                for name, (sign, offset) in so100.LIKE_ARM.items()
            }
            if any(
                not low <= raw[name] <= high
                for name, (_, low, high) in self.twin.joints.items()
                if name in raw
            ):
                continue  # past the SO-100's limits: it stops short instead
            body_q = self.twin.pose(angles, 50.0)
            for name, a, b in zip(
                ("upper arm", "forearm", "hand", "jaw hinge"),
                self.arm_pose(angles),
                self.twin_pose(body_q),
            ):
                self.assertLess(degrees(a, b), 0.5, f"{name} at {angles}")
            checked += 1

    def test_stops_at_its_own_limits(self) -> None:
        angles = {j.name: j.to_angle(j.centre) for j in arm.ROBOT.joints}
        angles["shoulder_lift"] = math.radians(-60)  # below where the SO-100 goes
        self.twin.pose(angles, 100.0)
        q = self.twin.state.joint_q.numpy()
        at, _, high = self.twin.joints["shoulder_lift"]
        self.assertAlmostEqual(float(q[at]), float(high), places=5)
        at, _, _ = self.twin.joints["gripper"]
        open_ = so100.JOINTS[-1].to_angle(100.0)
        self.assertAlmostEqual(float(q[at]), open_, places=5)

    def test_logs_its_meshes_once_and_a_pose_per_body(self) -> None:
        angles = {j.name: j.to_angle(j.centre) for j in arm.ROBOT.joints}
        with mock.patch("robot.play.twin.rr.log") as log:
            self.twin.send()
            sent = [call for call in log.call_args_list if call.kwargs.get("static")]
            self.twin.draw(angles, 50.0)
        m = self.twin.model
        self.assertEqual(sent[0].args[0], ROOT)
        self.assertEqual(len(sent), 1 + m.shape_count)  # placed, then its meshes
        posed = log.call_args_list[len(sent) :]
        self.assertEqual(len(posed), m.body_count)
        self.assertTrue(all(call.args[0].startswith(ROOT + "/") for call in posed))


class NormalsTest(unittest.TestCase):
    def test_points_out_of_a_counter_clockwise_face(self) -> None:
        vertices = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]], dtype=np.float32)
        out = normals(vertices, np.array([[0, 1, 2]]))
        np.testing.assert_allclose(out, [[0, 0, 1]] * 3)


if __name__ == "__main__":
    unittest.main()
