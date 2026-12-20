"""SO-101 new-calibration geometry shared by the leader and playground."""

# pyright: reportOptionalMemberAccess=false, reportArgumentType=false
import math
from functools import cache
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

from robot.robots import so_arm
from robot.robots.robot import point
from robot.stream import label

if TYPE_CHECKING:
    import newton

# At zero the arm faces +X. Inclinations from shoulder to elbow and elbow
# to wrist from the URDF's joint origins. The hand points horizontally and
# the trigger hinge leans 0.04868 rad below -Y. Leader wrist roll maps to forearm roll.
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
URDF = "so101_leader_new_calib.urdf"
TRIGGER_OPEN = math.pi / 4  # provisional URDF travel, closed at zero


def aligned(name: str, angle: float) -> float:
    """Unclamped angle on the big arm for the same link direction."""
    sign, offset = LIKE_ARM[name]
    return sign * (angle - offset)


@cache
def fetch() -> Path:
    """Cache the URDF and meshes independently of building the Newton model."""
    return so_arm.fetch("SO101", URDF)


@cache
def model() -> "newton.Model":
    """Read-only geometry for forward kinematics. Each twin owns its state."""
    import newton

    builder = newton.ModelBuilder(up_axis=newton.Axis.Z)
    path = fetch()
    builder.add_urdf(str(path), floating=False, enable_self_collisions=False)
    return builder.finalize(device="cpu", skip_validation_inertia=True)


@cache
def surface(body: int) -> np.ndarray:
    """Hull of the body's visual meshes, sufficient for reach and plane contact."""
    import newton
    from scipy.spatial import ConvexHull

    m = model()
    shapes = m.shape_body.numpy()
    places, scales = m.shape_transform.numpy(), m.shape_scale.numpy()
    vertices = np.concatenate(
        [
            point(places[i], np.asarray(mesh.vertices) * scales[i])
            for i, mesh in enumerate(m.shape_source)
            if shapes[i] == body and isinstance(mesh, newton.Mesh)
        ]
    )
    return vertices[ConvexHull(vertices).vertices]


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
        bodies = [label(name) for name in m.body_label]
        # The URDF also retains the follower's dummy gripper_frame_link.
        self.handle = bodies.index("handle_frame_link")
        self.wrist = bodies.index("gripper_link")
        self.trigger = bodies.index("trigger_link")
        names = [label(name) for name in m.joint_label]
        pan = m.joint_X_p.numpy()[names.index("shoulder_pan")]
        self.axis = np.array([pan[0], pan[1], 0.0])

    @staticmethod
    def wrist_orientation(angles: dict[str, float]) -> np.ndarray:
        """Hand relative to forearm in aligned axes, independent of upstream joints.

        Evaluate just the two URDF rotations so replay needs no meshes or Newton FK.
        """
        flex = aligned("wrist_flex", angles["wrist_flex"])
        roll = aligned("wrist_roll", angles["wrist_roll"])
        c, s = math.cos(flex), math.sin(flex)
        a, b = math.cos(roll), math.sin(roll)
        # Ry(-flex) @ Rx(roll)
        return np.array([[c, -s * b, -s * a], [0, a, -b], [s, c * b, c * a]])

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
        """Fixed handle reference and rigid contact surface relative to pan.

        The trigger moves independently, including when resting on the desk.
        """
        bodies = self.pose(angles)
        fixed = point(bodies[self.wrist], surface(self.wrist))
        return bodies[self.handle, :3] - self.axis, fixed - self.axis
