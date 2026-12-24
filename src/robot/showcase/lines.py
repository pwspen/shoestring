"""Sweep the viewer's tendon, housing and spring paths into thin tubes."""

import numpy as np
from scipy.interpolate import CubicSpline

from robot.robots import balance_view, cable_view
from robot.robots.arm import ArmSim

SIDES = 8


class Lines:
    def __init__(self, arm: ArmSim):
        self.arm = arm
        self.cables = cable_view.CableView(arm.arm, arm.dof)
        paths, colors, radii, owners = zip(*self.routes(), strict=True)
        counts = [len(p) - 1 for p in paths]
        self.radius = np.repeat(radii, counts)[:, None, None]
        self.colors = np.repeat(colors, np.multiply(counts, 2 * SIDES), axis=0) / 255
        self.owners = np.repeat(owners, np.multiply(counts, 2 * SIDES))
        i = np.arange(sum(counts))[:, None] * 2 * SIDES + np.arange(SIDES)
        j = np.roll(i, -1, axis=1)
        self.faces = np.stack(
            [i, j, i + SIDES, j, j + SIDES, i + SIDES], axis=-1
        ).flatten()

    def routes(self):
        arm = self.arm
        names = arm.model.body_label
        q = arm.state.joint_q.numpy()
        lift = q[arm.dof["shoulder_lift"]]
        crank = lift - q[arm.dof["elbow_flex"]]
        _, _, paths, colors, radii = balance_view.routes(
            arm.arm, (arm.lift_slide, arm.crank_slide), (lift, crank)
        )
        for path, color, radius in zip(paths, colors, radii, strict=True):
            yield path, color, radius, names.index("turret") + 1
        c = self.cables
        forearm = names.index("forearm") + 1
        # Bank and forearm turn together in the kinematic solver.
        for path in c.spans:
            yield path, c.color, c.radius, forearm
        for i, path in enumerate(c.wrist_paths(q[c.flex], q[c.deviation])):
            if i < 3:
                yield path, c.color, c.radius, forearm
            else:
                curve = CubicSpline(np.arange(len(path)), path)
                yield (
                    curve(np.linspace(0, len(path) - 1, 61)),
                    (80, 70, 112),
                    arm.arm.tripod.housing_od / 2,
                    forearm,
                )
        for path in c.tail_paths:
            yield path, c.color, c.radius, names.index("hand") + 1

    def mesh(self):
        paths = [np.asarray(path) for path, *_ in self.routes()]
        a = np.vstack([p[:-1] for p in paths])
        b = np.vstack([p[1:] for p in paths])
        axis = b - a
        axis /= np.maximum(np.linalg.norm(axis, axis=1, keepdims=True), 1e-12)
        u = np.cross(axis, np.eye(3)[np.argmin(abs(axis), axis=1)])
        u /= np.maximum(np.linalg.norm(u, axis=1, keepdims=True), 1e-12)
        v = np.cross(axis, u)
        angle = np.arange(SIDES)[:, None] * 2 * np.pi / SIDES
        n = u[:, None] * np.cos(angle) + v[:, None] * np.sin(angle)
        # Overlap adjacent cylinders slightly at bends.
        overlap = axis * self.radius[:, 0, :] * 0.16
        points = (
            np.stack([a - overlap, b + overlap], axis=1)[:, :, None, :]
            + (self.radius * n)[:, None]
        )
        return points.reshape(-1, 3), np.repeat(n[:, None], 2, axis=1).reshape(-1, 3)
