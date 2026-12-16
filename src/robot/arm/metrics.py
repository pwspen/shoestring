"""Rigid-body benchmark with a closed, neutral wrist and all four drive rods."""

import cmath
import math
from dataclasses import dataclass, replace

import numpy as np
from scipy.spatial.transform import Rotation

from robot.arm import balance, hubs, parts
from robot.arm.spec import Arm

G = 9.81


@dataclass
class Pose:
    lift: float
    fold: float
    tip: np.ndarray
    jacobian: np.ndarray
    inertia: np.ndarray
    weight: np.ndarray

    def diagonal(self, kg: float = 0) -> np.ndarray:
        """Locked-other-joint inertia in pan, lift, relative fold coordinates."""
        return np.diag(self.inertia + kg * self.jacobian.T @ self.jacobian)[:3]

    def apparent(self) -> np.ndarray:
        """Tip mass along each straight path at fixed wrist joint angles."""
        inverse = np.linalg.inv(self.jacobian[:, :3])
        return np.diag(inverse.T @ self.inertia[:3, :3] @ inverse)

    def hold(self, kg: float = 0) -> np.ndarray:
        """Gravity demand at drive outputs before spring assist, in N·m."""
        torque = self.weight + kg * G * self.jacobian[2]
        # Absolute crank angle = lift - fold. Transform by virtual work.
        torque[1] += torque[2]
        torque[2] *= -1
        return torque


class Assembly:
    def __init__(self, arm: Arm):
        self.arm = arm
        bodies, hinges = parts.assembly(arm, closed=True, mounted=True)
        self.hinges = [h for h in hinges if not h.closes]
        self.props = {k: parts.mass_properties(v) for k, v in bodies.items()}
        self.moving = sum(m for m, _, _ in self.props.values())
        self.total = self.moving + sum(s.mass for s in hubs.stationary(arm))
        self.swing = self.moving - self.props["turret"][0]
        distal = {"elbow_hub"}
        for h in self.hinges:
            if h.parent in distal:
                distal.add(h.child)
        self.distal = sum(m for k, (m, _, _) in self.props.items() if k in distal)

    def pose(self, lift: float, fold: float) -> Pose:
        """Forward kinematics and link Jacobians, angles in degrees."""
        q = np.radians([0, lift, fold, 0, 0, 0])
        rates = dict(
            zip((j.name for j in self.arm.joints[:-1]), np.eye(6), strict=True)
        )
        rates["elbow_flex_crank"] = rates["shoulder_lift"] - rates["elbow_flex"]
        zero = np.zeros((3, 6))
        frames = {parts.WORLD: (np.zeros(3), np.eye(3), zero, zero)}
        inertia = np.zeros((6, 6))
        weight = np.zeros(6)
        for h in self.hinges:
            p, parent, v, w = frames[h.parent]
            offset = parent @ h.at
            v = v + np.cross(w.T, offset).T
            # Pin rotation keeps the rods parallel to the upper arm.
            rate = (
                rates["elbow_flex"]
                if h.parent == "elbow_flex_crank"
                else rates.get(h.name, np.zeros(6))
            )
            w = w + np.outer(parent @ h.axis, rate)
            rotation = (
                parent @ Rotation.from_rotvec(np.array(h.axis) * (rate @ q)).as_matrix()
            )
            frames[h.child] = p + offset, rotation, v, w
            m, com, tensor = self.props[h.child]
            jac = v + np.cross(w.T, rotation @ com).T
            inertia += m * jac.T @ jac + w.T @ rotation @ tensor @ rotation.T @ w
            weight += m * G * jac[2]
        p, rotation, v, w = frames["jaw"]
        tip = rotation @ self.arm.claw_tip
        return Pose(lift, fold, p + tip, v + np.cross(w.T, tip).T, inertia, weight)

    def at(self, x: float, z: float) -> Pose:
        """Elbow-up solution at a shared benchmark point in the base frame."""
        upper = self.arm.links["upper_arm"].length
        straight = self.pose(0, 0).tip
        offset = self.arm.links["elbow_hub"].end[2]
        fore = complex(straight[0] - upper, offset)
        goal = complex(x, z - (straight[2] - offset))
        angle = math.acos(
            (abs(goal) ** 2 - upper**2 - abs(fore) ** 2) / (2 * upper * abs(fore))
        )
        lift = cmath.phase(goal) - cmath.phase(upper + cmath.rect(abs(fore), -angle))
        fold = angle + cmath.phase(fore)
        return self.pose(math.degrees(lift), math.degrees(fold))


def assistance(
    slides: tuple[balance.Slide, balance.Slide], lift: float, fold: float
) -> np.ndarray:
    return np.array(
        [
            0,
            slides[0].pull(math.radians(lift)).torque,
            slides[1].pull(math.radians(lift - fold)).torque,
            0,
            0,
            0,
        ]
    )


def retune(arm: Arm, original: Arm) -> tuple[balance.Slide, balance.Slide]:
    """Hypothetical rescaling of the original spring curves at fixed post height."""
    lift, x, z = parts.gravity_moments(arm, mounted=True)
    l0, x0, z0 = parts.gravity_moments(original, mounted=True)
    slides = balance.slides(arm)
    slides[1].phase = math.atan2(z, x)
    for slide, scale in zip(
        slides, (lift / l0, math.hypot(x, z) / math.hypot(x0, z0)), strict=True
    ):
        s = slide.spring
        # Scale force at every cable run while retaining the original initial tension.
        slide.spring = replace(
            s, rate=s.rate * scale, cable=s.cable + (1 / scale - 1) * s.initial / s.rate
        )
    return slides


def residuals(
    arm: Arm, slides: tuple[balance.Slide, balance.Slide]
) -> tuple[float, float]:
    """Peak absolute empty hold on a one-degree grid of each drive's travel."""
    lift, x, z = parts.gravity_moments(arm, mounted=True)
    lo, hi = arm.joints[arm.index["shoulder_lift"]].range
    crank_max = hi - arm.joints[arm.index["elbow_flex"]].range[0]

    def peak(slide, low, high, a, b):
        angles = np.radians(np.arange(low, high + 1e-8, 1))
        return max(
            abs(a * math.cos(q) - b * math.sin(q) - slide.pull(q).torque)
            for q in angles
        )

    return peak(slides[0], lo, hi, lift, 0), peak(
        slides[1], arm.drive.crank_min, crank_max, x, z
    )
