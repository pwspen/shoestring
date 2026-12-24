"""Pack both Newton models into one world-space triangle mesh for ray queries."""

import numpy as np
import warp as wp
from scipy.spatial.transform import Rotation

from robot.play.twin import Twin
from robot.robots.arm import ROBOT, ArmSim
from robot.showcase.lines import Lines
from robot.showcase.motion import LEADER, Routine


@wp.kernel
def transform(
    bodies: wp.array(dtype=wp.transform),
    owners: wp.array(dtype=int),
    vertices: wp.array(dtype=wp.vec3),
    normals: wp.array(dtype=wp.vec3),
    points: wp.array(dtype=wp.vec3),
    shading: wp.array(dtype=wp.vec3),
):
    i = wp.tid()
    pose = bodies[owners[i]]
    points[i] = wp.transform_point(pose, vertices[i])
    shading[i] = wp.transform_vector(pose, normals[i])


class Scene:
    def __init__(self):
        self.routine = Routine({j.name: j.range for j in ROBOT.joints})
        self.arm = ArmSim(ROBOT, solver="kinematic", targets=self.routine)
        self.leader = Twin(LEADER)
        vertices, normals, owners, faces, colors = [], [], [], [], []
        start = 0
        self.bases = []
        for model, offset in [
            (self.arm.model, 0),
            (self.leader.model, self.arm.model.body_count),
        ]:
            poses = model.shape_transform.numpy()
            scales = model.shape_scale.numpy()
            rgb = model.shape_color.numpy()
            bodies = model.shape_body.numpy()
            first = len(vertices)
            for i, mesh in enumerate(model.shape_source):
                rotation = Rotation.from_quat(poses[i, 3:])
                p = rotation.apply(mesh.vertices * scales[i]) + poses[i, :3]
                vertices.append(p)
                normals.append(rotation.apply(mesh.normals / scales[i]))
                owners.append(np.full(len(p), offset + int(bodies[i]) + 1))
                faces.append(mesh.indices + start)
                colors.append(np.tile(rgb[i], (len(mesh.indices) // 3, 1)))
                start += len(p)
            # Support each robot at the bottom face of its own base plate.
            base = -1 if offset == 0 else 0
            self.bases.append(
                -min(
                    vertices[first + i][:, 2].min()
                    for i in np.flatnonzero(bodies == base)
                )
            )
        self.lines = Lines(self.arm)
        self.line_start = start
        points, shading = self.lines.mesh()
        vertices.append(points)
        normals.append(shading)
        colors.append(self.lines.colors)
        faces.append(self.lines.faces + start)
        owners.append(self.lines.owners)
        self.vertices = wp.array(np.concatenate(vertices), dtype=wp.vec3)
        self.normals = wp.array(np.concatenate(normals), dtype=wp.vec3)
        self.owners = wp.array(np.concatenate(owners), dtype=int)
        self.colors = wp.array(np.concatenate(colors), dtype=wp.vec3)
        self.points = wp.empty_like(self.vertices)
        self.shading = wp.empty_like(self.normals)
        self.place(0)
        # Use the mesh velocity channel for barycentric interpolation of
        # split vertex normals. Movement comes from fresh FK at each sample.
        self.mesh = wp.Mesh(
            self.points,
            wp.array(np.concatenate(faces), dtype=int),
            velocities=self.shading,
        )

    def place(self, t: float):
        arm = self.arm
        arm.send(self.routine(t))
        arm.pose()
        pose = self.leader.from_sim(ROBOT, arm.goal)
        a = np.vstack(([0, 0, 0, 0, 0, 0, 1], arm.state.body_q.numpy()))
        b = self.leader.pose(pose).copy()
        a[:, 2] += self.bases[0]
        b[:, :3] += self.leader.at
        b[:, 2] += self.bases[1]
        points, shading = self.lines.mesh()
        wp.copy(
            self.vertices, wp.array(points, dtype=wp.vec3), dest_offset=self.line_start
        )
        wp.copy(
            self.normals, wp.array(shading, dtype=wp.vec3), dest_offset=self.line_start
        )
        transforms = wp.array(np.vstack((a, b)), dtype=wp.transform)
        wp.launch(
            transform,
            len(self.vertices),
            inputs=[
                transforms,
                self.owners,
                self.vertices,
                self.normals,
                self.points,
                self.shading,
            ],
        )
