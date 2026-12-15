"""SO-101 new-calibration geometry shared by the leader and playground."""

# pyright: reportOptionalMemberAccess=false, reportArgumentType=false
import math
from functools import cache
from typing import TYPE_CHECKING

import numpy as np

from robot.robots import so_arm
from robot.robots.robot import point
from robot.stream import label

if TYPE_CHECKING:
    import newton

# At zero the arm faces +X. Inclinations from shoulder to elbow and elbow
# to wrist from the URDF's joint origins. The hand points horizontally and
# the jaw hinge leans 0.04868 rad below -Y. Forearm roll has no counterpart.
UPPER = math.atan2(0.11257, 0.028)
LOWER = math.atan2(0.0052, 0.1349)
# SO-101 angle = sign * big arm angle + offset (radians).
LIKE_ARM = {
    "shoulder_pan": (-1, 0.0),
    "shoulder_lift": (-1, UPPER),
    "elbow_flex": (1, LOWER - UPPER),
    "wrist_flex": (-1, -LOWER),
    "wrist_roll": (-1, math.pi / 2 + 0.0486795),
}
JAW_OPEN = 1.74533  # URDF upper limit, closed at zero


def aligned(name: str, angle: float) -> float:
    """Unclamped angle on the big arm for the same link direction."""
    sign, offset = LIKE_ARM[name]
    return sign * (angle - offset)


@cache
def model() -> "newton.Model":
    """Read-only geometry for forward kinematics. Each twin owns its state."""
    import newton

    builder = newton.ModelBuilder(up_axis=newton.Axis.Z)
    path = so_arm.fetch("SO101", "so101_new_calib.urdf")
    builder.add_urdf(str(path), floating=False, enable_self_collisions=False)
    return builder.finalize(device="cpu", skip_validation_inertia=True)


@cache
def _jaws() -> tuple[list[tuple[int, np.ndarray]], list[tuple[int, np.ndarray]]]:
    """Read-only fingertip and plane contact geometry shared across poses."""
    import newton
    from scipy.spatial import ConvexHull

    m = model()
    names = [label(name) for name in m.joint_label]
    shapes = m.shape_body.numpy()
    places, scales = m.shape_transform.numpy(), m.shape_scale.numpy()
    tips = []
    surfaces = []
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
        tips.append((child, far))
        # Only convex hull vertices can be first to touch any plane.
        surfaces.append((child, vertices[ConvexHull(vertices).vertices]))
    return tips, surfaces


class Kinematics:
    """One CPU pose, shared geometry for desk touches and the drawn twin."""

    def __init__(self) -> None:
        self.model = model()
        self.state = self.model.state()
        m = self.model
        starts, dofs = m.joint_q_start.numpy(), m.joint_qd_start.numpy()
        lower, upper = m.joint_limit_lower.numpy(), m.joint_limit_upper.numpy()
        self.joints = {}  # name → its coordinate and limits
        for i, name in enumerate(m.joint_label):
            if starts[i + 1] > starts[i]:
                dof = int(dofs[i])
                self.joints[label(name)] = (int(starts[i]), lower[dof], upper[dof])
        # The pan axis at base level, and the tips of the two jaws: on each
        # jaw's body, the vertex farthest from where it's hinged.
        names = [label(name) for name in m.joint_label]
        pan = m.joint_X_p.numpy()[names.index("shoulder_pan")]
        self.axis = np.array([pan[0], pan[1], 0.0])
        self.tips, self.surfaces = _jaws()

    def pose(self, angles: dict[str, float]) -> np.ndarray:
        """Each body's pose in the SO-101 frame from its own joint radians."""
        import newton

        s = self.state
        q = s.joint_q.numpy()
        for name, (at, _, _) in self.joints.items():
            q[at] = angles[name]
        s.joint_q.assign(q)
        newton.eval_fk(self.model, s.joint_q, s.joint_qd, s)
        return s.body_q.numpy()

    def grip(self, angles: dict[str, float]) -> tuple[np.ndarray, np.ndarray]:
        """Midpoint of the two tips and both contact surfaces relative to pan."""
        bodies = self.pose(angles)
        tips = [point(bodies[i], at) for i, at in self.tips]
        surfaces = [point(bodies[i], vs) for i, vs in self.surfaces]
        return np.mean(tips, axis=0) - self.axis, np.concatenate(surfaces) - self.axis
