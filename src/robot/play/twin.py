"""An SO-100 drawn beside the robot, holding the robot's pose, for scale. See
play.md.

Only drawn: a separate Newton model of the SO-100 on the CPU turns the
robot's joint angles, mapped by `so100.LIKE_ARM`, into its bodies' poses.
`send` logs its meshes under /model/so100, placed and turned to face the
robot's way; each `draw` logs one transform per body.
"""

# Newton types its arrays Optional; the calls here follow its examples.
# pyright: reportOptionalMemberAccess=false, reportArgumentType=false

import math

import newton
import numpy as np
import rerun as rr

from robot.play.scene import point
from robot.robots import so100
from robot.stream import label, rgba

ROOT = "/model/so100"


def normals(vertices: np.ndarray, faces: np.ndarray) -> np.ndarray:
    """Each vertex's normal, the area-weighted mean of its faces'."""
    a, b, c = (vertices[faces[:, k]] for k in range(3))
    face = np.cross(b - a, c - a)
    out = np.zeros_like(vertices)
    for k in range(3):
        np.add.at(out, faces[:, k], face)
    return out / np.maximum(np.linalg.norm(out, axis=1, keepdims=True), 1e-12)


class Twin:
    def __init__(self, at: tuple[float, float, float]) -> None:
        """Raises OSError if the SO-100's model can't be downloaded."""
        self.at = at
        self.model = so100.model(0.0, False, "cpu")
        self.state = self.model.state()
        m = self.model
        starts, dofs = m.joint_q_start.numpy(), m.joint_qd_start.numpy()
        lower, upper = m.joint_limit_lower.numpy(), m.joint_limit_upper.numpy()
        self.joints = {}  # name → its coordinate and limits
        for i, name in enumerate(m.joint_label):
            if starts[i + 1] > starts[i]:
                dof = int(dofs[i])
                self.joints[label(name)] = (int(starts[i]), lower[dof], upper[dof])
        self.gripper = next(j for j in so100.JOINTS if j.name == "gripper")
        self.bodies = [f"{ROOT}/{label(name)}" for name in m.body_label]
        # The pan axis at base level, and the tips of the two jaws: on each
        # jaw's body, the vertex farthest from where it's hinged.
        names = [label(name) for name in m.joint_label]
        pan = m.joint_X_p.numpy()[names.index("shoulder_pan")]
        self.axis = np.array([pan[0], pan[1], 0.0])
        shapes = m.shape_body.numpy()
        self.tips = []
        for joint in ("wrist_roll", "gripper"):  # each turns one jaw
            child = int(m.joint_child.numpy()[names.index(joint)])
            vertices = np.concatenate(
                [
                    np.asarray(mesh.vertices) * m.shape_scale.numpy()[i]
                    for i, mesh in enumerate(m.shape_source)
                    if shapes[i] == child and isinstance(mesh, newton.Mesh)
                ]
            )
            far = vertices[np.argmax(np.linalg.norm(vertices, axis=1))]
            self.tips.append((child, far))

    def pose(self, angles: dict[str, float], open_: float) -> np.ndarray:
        """Each body's pose in the SO-100's frame for the robot's joint
        `angles` (rad) and its gripper `open_` (%), each joint stopped at
        its own limits."""
        q = self.state.joint_q.numpy()
        for name, (sign, offset) in so100.LIKE_ARM.items():
            q[self.joints[name][0]] = sign * angles[name] + offset
        q[self.joints["gripper"][0]] = self.gripper.to_angle(open_)
        for at, low, high in self.joints.values():
            q[at] = min(max(q[at], low), high)
        self.state.joint_q.assign(q)
        s = self.state
        newton.eval_fk(self.model, s.joint_q, s.joint_qd, s)
        return s.body_q.numpy()

    def send(self) -> None:
        """Where it stands, and its meshes; static, so sent again now and then."""
        turn = -so100.FACING / 2  # half the yaw onto the robot's +x
        rr.log(
            ROOT,
            rr.Transform3D(
                translation=self.at,
                quaternion=rr.Quaternion(xyzw=[0, 0, math.sin(turn), math.cos(turn)]),
            ),
            static=True,
        )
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
                    vertex_normals=normals(vertices, faces),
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

    def draw(self, angles: dict[str, float], open_: float) -> np.ndarray:
        """Pose it; its bodies' poses in its own frame."""
        body_q = self.pose(angles, open_)
        for path, xform in zip(self.bodies, body_q):
            rr.log(
                path,
                rr.Transform3D(
                    translation=xform[:3], quaternion=rr.Quaternion(xyzw=xform[3:7])
                ),
            )
        return body_q
