"""Model-based damping for the arm's three turret motors, in motor coordinates."""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

import newton
import numpy as np
from scipy.spatial.transform import Rotation

from robot.arm.model import loop_q

if TYPE_CHECKING:
    from robot.arm.spec import Arm


# Output-referred speeds. An uncrossed 2:1 loop rides on the lifting arm.
JOINT_TO_MOTOR = np.array([[1, 0, 0], [0, 1, 0], [0, -0.5, 1]], dtype=float)
DAMPING_RATIO = 1.0
MODEL_PERIOD = 0.01  # seconds between inertia updates; feedback runs every step
VELOCITY_TIME = 0.04  # seconds of smoothing on command derivatives only
STALE = 0.1  # seconds without a usable command sample


def damping_matrix(inertia: np.ndarray, stiffness: float) -> np.ndarray:
    """With equal motor stiffness, the eigenvectors of M are the normal modes."""
    mass, modes = np.linalg.eigh(inertia)
    gains = 2 * DAMPING_RATIO * np.sqrt(stiffness * mass)
    return (modes * gains) @ modes.T


class Inertia:
    """Project all the links' kinetic energies onto pan, lift and motor fold.

    The wrist and fingers move with the forearm for this calculation, at their
    current angles. Joint frames in arm.model have identity local rotations.
    """

    def __init__(
        self, arm: Arm, model: newton.Model, *, closed: bool, joints: int | None = None
    ):
        # The revolutes of the arm precede any free playground props. Each
        # motor's unit motion propagates through the same loops as FK.
        names = []
        for label, kind in zip(
            model.joint_label[:joints], model.joint_type.numpy()[:joints], strict=True
        ):
            if kind != newton.JointType.REVOLUTE:
                break
            names.append(label.split("/")[-1])
        columns = []
        for motion in np.linalg.inv(JOINT_TO_MOTOR).T:
            rates = dict.fromkeys(names, 0.0)
            rates.update(zip(names[:3], motion, strict=True))
            if closed:
                rates.update(loop_q(arm, rates))
            columns.append(rates)
        rates = np.array([[column[name] for column in columns] for name in names])
        n = len(names)
        rotor = model.joint_armature.numpy()[:n]
        self.rotor = rates.T @ (rotor[:, None] * rates)
        self.axes = model.joint_axis.numpy()[:n]
        self.anchors = model.joint_X_c.numpy()[:n, :3]
        self.child = model.joint_child.numpy()[:n]
        # Accumulate the hinges on each body's path. A loop closer contributes
        # armature but its child already has a path through the tree.
        paths = {}
        for i, (parent, body) in enumerate(
            zip(model.joint_parent.numpy()[:n], self.child, strict=True)
        ):
            if body in paths:
                continue
            path = np.zeros_like(rates) if parent < 0 else paths[parent].copy()
            path[i] = rates[i]
            paths[body] = path
        self.path = np.stack([paths[i] for i in range(len(paths))])
        self.gravity = model.gravity.numpy()[0]
        self.mass = model.body_mass.numpy()[: len(paths)]
        self.com = model.body_com.numpy()[: len(paths)]
        self.tensor = model.body_inertia.numpy()[: len(paths)]

    def dynamics(self, poses: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Motor inertia and gravity holding effort from the same COM Jacobians."""
        bodies = poses[: len(self.mass)]
        rotation = Rotation.from_quat(bodies[:, 3:]).as_matrix()
        centres = bodies[:, :3] + (rotation @ self.com[..., None])[..., 0]
        axes = (rotation[self.child] @ self.axes[..., None])[..., 0]
        anchors = (
            bodies[self.child, :3]
            + (rotation[self.child] @ self.anchors[..., None])[..., 0]
        )
        # Each hinge moves a centre at axis × (centre - anchor).
        angular = np.einsum("bhm,hx->bmx", self.path, axes)
        linear = np.cross(angular, centres[:, None, :]) + np.einsum(
            "bhm,hx->bmx", self.path, np.cross(anchors, axes)
        )
        local = angular @ rotation
        matrix = self.rotor + (
            self.mass[:, None, None] * (linear @ linear.transpose(0, 2, 1))
            + local @ self.tensor @ local.transpose(0, 2, 1)
        ).sum(axis=0)
        hold = -(self.mass @ (linear @ self.gravity))
        return matrix, hold

    def matrix(self, poses: np.ndarray) -> np.ndarray:
        return self.dynamics(poses)[0]


class CommandMotion:
    """Estimate motor motion from successive limited goals, in simulation time."""

    def __init__(self, speed: np.ndarray):
        self.speed = speed
        self.time = -math.inf
        self.position = np.zeros(3)
        self.samples = np.zeros((3, 3))
        self.velocity = np.zeros(3)
        self.acceleration = np.zeros(3)

    def sample(self, now: float, position: np.ndarray) -> None:
        dt = now - self.time
        delta = position - self.position
        self.time, self.position = now, position.copy()
        if not 0 < dt < STALE:
            self.samples.fill(0)
            self.velocity.fill(0)
            self.acceleration.fill(0)
            return

        # An isolated position step should get position feedback alone.
        # Reject impossible speeds before taking the median of three slopes.
        slope = delta / dt
        self.samples[:-1] = self.samples[1:]
        self.samples[-1] = np.where(abs(slope) <= self.speed, slope, 0.0)
        target = np.median(self.samples, axis=0)
        change = -math.expm1(-dt / VELOCITY_TIME) * (target - self.velocity)
        self.velocity += change
        self.acceleration = change / dt
