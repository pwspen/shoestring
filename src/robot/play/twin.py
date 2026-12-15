"""SO-101 on its own pedestal. Forward kinematics only, from the leader's
measured pose or the simulated arm's angles when no leader is connected.
See play.md.
"""

# Newton types its arrays Optional; the calls here follow its examples.
# pyright: reportOptionalMemberAccess=false, reportArgumentType=false

import newton
import numpy as np
import rerun as rr

from robot.robots import so101
from robot.robots.robot import point
from robot.stream import label, rgba

ROOT = "/model/so101"


class Twin(so101.Kinematics):
    def __init__(self, at: tuple[float, float, float]) -> None:
        """Raises OSError if the SO-101's model can't be downloaded."""
        super().__init__()
        self.at = at
        self.bodies = [f"{ROOT}/{label(name)}" for name in self.model.body_label]
        self.physical = [
            i for i, name in enumerate(self.bodies) if not name.endswith("_frame_link")
        ]

    def from_arm(self, angles: dict[str, float], open_: float) -> dict[str, float]:
        """Without a leader, copy the simulated arm as far as the SO-101 can."""
        pose = {
            name: sign * angles[name] + offset
            for name, (sign, offset) in so101.LIKE_ARM.items()
        }
        pose["gripper"] = so101.TRIGGER_OPEN * open_ / 100
        for name, (_, low, high) in self.joints.items():
            pose[name] = min(max(pose[name], low), high)
        return pose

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

    def extent(self, body_q: np.ndarray) -> np.ndarray:
        """Joint locations and the physical handle and trigger, excluding dummy frames."""
        return np.concatenate(
            [
                body_q[self.physical, :3],
                point(body_q[self.wrist], so101.surface(self.wrist)),
                point(body_q[self.trigger], so101.surface(self.trigger)),
            ]
        )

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
