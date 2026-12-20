"""Rigid-body benchmark with closed fingers and two open capstan loops."""

import math
from dataclasses import dataclass, replace

import numpy as np
from scipy.spatial.transform import Rotation

from robot.arm import balance, hubs, parts
from robot.arm.spec import Arm

G = 9.81


def drives(torque: np.ndarray) -> np.ndarray:
    """Convert joint torques to drive outputs by virtual work, last axis."""
    result = torque.copy()
    # Positive elbow drive elevation = lift/2 - fold.
    result[..., 1] += 0.5 * torque[..., 2]
    result[..., 2] *= -1
    return result


@dataclass
class Pose:
    """One pose or a batch, with angles in degrees and Cartesian axes X, Y, Z."""

    lift: float | np.ndarray
    fold: float | np.ndarray
    tip: np.ndarray
    jacobian: np.ndarray
    inertia: np.ndarray
    weight: np.ndarray

    def diagonal(self, kg: float = 0) -> np.ndarray:
        """Locked-other-joint inertia in pan, lift, relative fold coordinates."""
        return (
            np.diagonal(self.inertia, axis1=-2, axis2=-1)
            + kg * np.sum(self.jacobian**2, axis=-2)
        )[..., :3]

    def apparent(self) -> np.ndarray:
        """Tip mass along each straight path at fixed wrist joint angles."""
        inverse = np.linalg.inv(self.jacobian[..., :3])
        return np.sum(inverse * (self.inertia[..., :3, :3] @ inverse), axis=-2)

    def hold(self, kg: float = 0) -> np.ndarray:
        """Gravity demand at drive outputs before spring assist, in N·m."""
        return drives(self.weight + kg * G * self.jacobian[..., 2, :])


def _shift(v, w, offset):
    return v + np.cross(w, offset[..., :, None], axis=-2)


def contribution(frame, props):
    """Joint inertia and gravity from mass properties in this body's frame."""
    _, rotation, v, w = frame
    mass, com, tensor = props
    jac = _shift(v, w, rotation @ com)
    local = rotation.swapaxes(-2, -1) @ w
    inertia = (
        mass * jac.swapaxes(-2, -1) @ jac + local.swapaxes(-2, -1) @ tensor @ local
    )
    return inertia, mass * G * jac[..., 2, :]


class Assembly:
    def __init__(self, arm: Arm):
        self.arm = arm
        bodies, hinges = parts.assembly(arm, closed=True, mounted=True)
        self.hinges = [h for h in hinges if not h.closes]
        self.bodies = bodies
        self.props = {k: parts.mass_properties(v) for k, v in bodies.items()}
        self.moving = sum(m for m, _, _ in self.props.values())
        self.total = self.moving + sum(s.mass for s in hubs.stationary(arm))
        self.swing = self.moving - self.props["turret"][0]
        distal = {"elbow_hub"}
        for h in self.hinges:
            if h.parent in distal:
                distal.add(h.child)
        self.distal = sum(m for k, (m, _, _) in self.props.items() if k in distal)

    def motions(self, lift, fold, pitch=0.0):
        """Forward kinematics for scalars or arrays. Pan, rolls and jaws stay at zero."""
        angles = np.broadcast_arrays(lift, fold, pitch)
        shape = angles[0].shape
        q = np.zeros((*shape, 6))
        q[..., 1], q[..., 2], q[..., 4] = np.radians(angles)
        rates = dict(
            zip((j.name for j in self.arm.joints[:-1]), np.eye(6), strict=True)
        )
        rates["elbow_flex_crank"] = rates["shoulder_lift"] - rates["elbow_flex"]
        zero = np.zeros((3, 6))
        frames = {parts.WORLD: (np.zeros(3), np.eye(3), zero, zero)}
        for h in self.hinges:
            p, parent, v, w = frames[h.parent]
            offset = parent @ h.at
            v = _shift(v, w, offset)
            # Pin rotation keeps the rods parallel to the upper arm.
            rate = (
                rates["elbow_flex"]
                if h.parent == "elbow_flex_crank"
                else rates.get(h.name, np.zeros(6))
            )
            w = w + (parent @ h.axis)[..., :, None] * rate
            angle = (q @ rate).reshape(-1, 1)
            rotation = parent @ Rotation.from_rotvec(
                angle * h.axis
            ).as_matrix().reshape(*shape, 3, 3)
            frames[h.child] = p + offset, rotation, v, w
        return frames

    def pose(self, lift, fold, pitch=0.0) -> Pose:
        frames = self.motions(lift, fold, pitch)
        shape = np.broadcast_shapes(np.shape(lift), np.shape(fold), np.shape(pitch))
        inertia = np.zeros((*shape, 6, 6))
        weight = np.zeros((*shape, 6))
        for h in self.hinges:
            matrix, gravity = contribution(frames[h.child], self.props[h.child])
            inertia += matrix
            weight += gravity
        p, rotation, v, w = frames["jaw"]
        tip = rotation @ self.arm.claw_tip
        return Pose(lift, fold, p + tip, _shift(v, w, tip), inertia, weight)

    def angles(self, x, z, *, downward=False):
        """Elbow-up planar inverse kinematics. NaN outside the two-link annulus."""
        upper = self.arm.links["upper_arm"].length
        shoulder = self.arm.arm.shoulder_height + self.hinges[0].at[2]
        hand = self.arm.links["hand"].length + self.arm.claw_tip[0]
        fore = complex(
            self.arm.links["forearm"].length, self.arm.links["elbow_hub"].end[2]
        )
        goal = x + 1j * (z - shoulder)
        if downward:
            goal += 1j * hand
        else:
            fore += hand
        cosine = (abs(goal) ** 2 - upper**2 - abs(fore) ** 2) / (2 * upper * abs(fore))
        with np.errstate(invalid="ignore"):
            angle = np.arccos(cosine)
        lift = np.degrees(
            np.angle(goal) - np.angle(upper + abs(fore) * np.exp(-1j * angle))
        )
        fold = np.degrees(angle + np.angle(fore))
        pitch = fold - lift - 90 if downward else np.zeros_like(fold)
        return lift, fold, pitch

    def at(self, x: float, z: float) -> Pose:
        """Elbow-up solution at a shared benchmark point in the base frame."""
        lift, fold, pitch = self.angles(x, z)
        if not np.isfinite(lift):
            raise ValueError("target outside two-link reach")
        return self.pose(float(lift), float(fold), float(pitch))


def assistance(slides: tuple[balance.Slide, balance.Slide], lift, fold) -> np.ndarray:
    """Spring torques in drive coordinates, using the actual pulley routes."""
    angles = np.radians(np.broadcast_arrays(lift, fold))
    result = np.zeros((*angles.shape[1:], 6))
    for i, (slide, angle) in enumerate(
        zip(slides, (angles[0], angles[0] - angles[1]), strict=True), 1
    ):
        if i == 2 and not slide.fixed:
            continue  # Standard has no forearm takeoff.
        samples, indices = np.unique(angle, return_inverse=True)
        values = np.array([slide.pull(q).torque for q in samples])
        result[..., i] = values[indices].reshape(angle.shape)
    result[..., 1] += 0.5 * result[..., 2]
    return result


def retune(arm: Arm, original: Arm) -> tuple[balance.Slide, balance.Slide]:
    """Hypothetical rescaling of the original spring curves at fixed post height."""
    lift, x, z = parts.gravity_moments(arm, mounted=True)
    l0, x0, z0 = parts.gravity_moments(original, mounted=True)
    slides = balance.slides(original)
    rate, cable = original.balance.lift_reference
    slides[0].spring = replace(slides[0].spring, study_rate=rate, cable=cable)
    slides[1].phase = math.atan2(z, x)
    for slide, scale in zip(
        slides, (lift / l0, math.hypot(x, z) / math.hypot(x0, z0)), strict=True
    ):
        s = slide.spring
        # Scale force at every cable run while retaining the original initial tension.
        slide.spring = replace(
            s,
            study_rate=s.rate * scale,
            cable=s.cable + (1 / scale - 1) * s.initial / s.rate,
        )
    return slides


def mass_of_upper(arm):
    return parts.mass_properties(parts.assembly(arm, mounted=True)[0]["upper_arm"])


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

    if not arm.linkage_reference:
        lifts, folds = np.meshgrid(
            np.arange(lo, hi + 1),
            np.arange(arm.joints[2].range[0], arm.joints[2].range[1] + 1),
        )
        keep = lifts - folds >= arm.drive.crank_min
        theta = np.radians(lifts - folds)
        fore = x * np.cos(theta) - z * np.sin(theta)
        mass, centre, _ = mass_of_upper(arm)
        demand = (
            lift * np.cos(np.radians(lifts))
            - G * mass * centre[2] * np.sin(np.radians(lifts))
            + fore / 2
        )
        assist = np.array([slides[0].pull(v).torque for v in np.radians(lifts[0])])
        return np.max(abs(demand - assist)[keep]), np.max(abs(fore)[keep])
    return peak(slides[0], lo, hi, lift, 0), peak(
        slides[1], arm.drive.crank_min, crank_max, x, z
    )
