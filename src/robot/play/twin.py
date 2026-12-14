"""SO-101 on its own pedestal. Forward kinematics only, from the leader's
measured pose or the simulated arm's angles when no leader is connected.
See play.md.
"""

# Newton types its arrays Optional; the calls here follow its examples.
# pyright: reportOptionalMemberAccess=false, reportArgumentType=false

import newton
import numpy as np
import rerun as rr

from robot.play.scene import point
from robot.robots import so101
from robot.stream import label, rgba

ROOT = "/model/so101"


class Twin:
    def __init__(self, at: tuple[float, float, float]) -> None:
        """Raises OSError if the SO-101's model can't be downloaded."""
        self.at = at
        self.model = so101.model()
        self.state = self.model.state()
        m = self.model
        starts, dofs = m.joint_q_start.numpy(), m.joint_qd_start.numpy()
        lower, upper = m.joint_limit_lower.numpy(), m.joint_limit_upper.numpy()
        self.joints = {}  # name → its coordinate and limits
        for i, name in enumerate(m.joint_label):
            if starts[i + 1] > starts[i]:
                dof = int(dofs[i])
                self.joints[label(name)] = (int(starts[i]), lower[dof], upper[dof])
        self.bodies = [f"{ROOT}/{label(name)}" for name in m.body_label]
        # The pan axis at base level, and the tips of the two jaws: on each
        # jaw's body, the vertex farthest from where it's hinged.
        names = [label(name) for name in m.joint_label]
        pan = m.joint_X_p.numpy()[names.index("shoulder_pan")]
        self.axis = np.array([pan[0], pan[1], 0.0])
        shapes = m.shape_body.numpy()
        places, scales = m.shape_transform.numpy(), m.shape_scale.numpy()
        self.tips = []
        for joint in ("wrist_roll", "gripper"):  # each turns one jaw
            child = int(m.joint_child.numpy()[names.index(joint)])
            vertices = np.concatenate(
                [
                    point(places[i], np.asarray(mesh.vertices) * scales[i])
                    for i, mesh in enumerate(m.shape_source)
                    if shapes[i] == child and isinstance(mesh, newton.Mesh)
                ]
            )
            far = vertices[np.argmax(np.linalg.norm(vertices, axis=1))]
            self.tips.append((child, far))

    def from_arm(self, angles: dict[str, float], open_: float) -> dict[str, float]:
        """Without a leader, copy the simulated arm as far as the SO-101 can."""
        pose = {
            name: sign * angles[name] + offset
            for name, (sign, offset) in so101.LIKE_ARM.items()
        }
        pose["gripper"] = so101.JAW_OPEN * open_ / 100
        for name, (_, low, high) in self.joints.items():
            pose[name] = min(max(pose[name], low), high)
        return pose

    def pose(self, angles: dict[str, float]) -> np.ndarray:
        """Each body's pose in the SO-101 frame from its own joint radians."""
        s = self.state
        q = s.joint_q.numpy()
        for name, (at, _, _) in self.joints.items():
            q[at] = angles[name]
        s.joint_q.assign(q)
        newton.eval_fk(self.model, s.joint_q, s.joint_qd, s)
        return s.body_q.numpy()

    def send(self) -> None:
        """Where it stands, and its meshes; static, so sent again now and then."""
        rr.log(ROOT, rr.Transform3D(translation=self.at), static=True)
        m = self.model
        bodies, places = m.shape_body.numpy(), m.shape_transform.numpy()
        scales, colours = m.shape_scale.numpy(), m.shape_color.numpy()
        for i, mesh in enumerate(m.shape_source):
            if not isinstance(mesh, newton.Mesh):
                continue
            vertices = np.asarray(mesh.vertices, dtype=np.float32)
            faces = np.asarray(mesh.indices, dtype=np.int32).reshape(-1, 3)
            place = places[i]
            rr.log(
                f"{self.bodies[bodies[i]]}/part{i}",
                rr.Mesh3D(
                    vertex_positions=vertices,
                    triangle_indices=faces,
                    vertex_normals=mesh.normals,
                    albedo_factor=rgba(colours[i], 1.0),
                ),
                rr.Transform3D(
                    translation=place[:3],
                    quaternion=rr.Quaternion(xyzw=place[3:7]),
                    scale=scales[i],
                ),
                static=True,
            )

    def tip(self, body_q: np.ndarray) -> np.ndarray:
        """Its fingertip, the fixed jaw's tip, in its own frame."""
        body, at = self.tips[0]
        return point(body_q[body], at)

    def extent(self, body_q: np.ndarray) -> np.ndarray:
        """Where its joints and jaw tips are, in its own frame."""
        tips = [point(body_q[body], at) for body, at in self.tips]
        return np.concatenate([body_q[1:, :3], tips])

    def draw(self, angles: dict[str, float]) -> np.ndarray:
        """Pose it; its bodies' poses in its own frame."""
        body_q = self.pose(angles)
        for path, xform in zip(self.bodies, body_q):
            rr.log(
                path,
                rr.Transform3D(
                    translation=xform[:3], quaternion=rr.Quaternion(xyzw=xform[3:7])
                ),
            )
        return body_q
