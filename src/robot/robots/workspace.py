"""Map calibrated gestures to the large arm's radial plane and solve within its stops."""

from functools import cache
from math import atan2, cos, pi, sin

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.optimize import minimize

from robot.arm.clearance import vertical_grasp
from robot.robots.arm import ARM, ROBOT
from robot.robots.cartesian import (
    BOUNDS,
    HUB,
    LOWER,
    NAMES,
    SHOULDER,
    STOP,
    TOP,
    UPPER,
    Grip,
)
from robot.robots.workspace_profile import Handle, Profile, Sample

AXES = (*NAMES[1:], "wrist_roll")
LIMITS = np.vstack(
    [BOUNDS[1:], np.radians(ROBOT.joints[ROBOT.index["wrist_roll"]].range)]
)
START, END = np.radians(ARM.stops.hand_guide)
PITCH = np.array([1.0, -1.0, 1.0, 0.0])
WEIGHTS = np.array([1.0, 0.0, 100.0])  # radial reach and lowest vertex height


@cache
def endpoints() -> tuple[np.ndarray, np.ndarray]:
    """Vertical, base-clear tuck and longest horizontal wrist reach."""
    near = vertical_grasp(ARM)
    tucked = np.radians([near.lift, near.fold, near.pitch, 0.0])
    elbow = LIMITS[1, 0]
    # The elbow hub offsets the forearm from the elbow axis.
    fore = complex(LOWER, HUB) * np.exp(-1j * elbow)
    lift = -atan2(fore.imag, UPPER + fore.real)
    return tucked, np.array([lift, elbow, elbow - lift, 0.0])


def margins(q: np.ndarray) -> np.ndarray:
    """Crank and both sides of the wrist guide used by arm.limit_targets."""
    lift, fold, bend, roll = q
    free = min(1.0, max(0.0, (END - fold) / (END - START)))
    # Stay inside the linear envelope and meet the fully guided section
    # tangentially. A sharp corner here can trap the optimizer at END.
    free *= free * (2 - free)
    centre = (1 - free) * (fold - lift - pi / 2)
    return np.array(
        [
            lift - fold - STOP,
            bend - centre - free * LIMITS[2, 0],
            centre + free * LIMITS[2, 1] - bend,
            roll - free * LIMITS[3, 0],
            free * LIMITS[3, 1] - roll,
        ]
    )


def project(q: np.ndarray) -> np.ndarray:
    """Make warm starts and unfinished iterations feasible exactly as the bus does."""
    goal = {
        name + ".pos": float(v) for name, v in zip(AXES, np.degrees(q), strict=True)
    }
    goal.update({"shoulder_pan.pos": 0.0, "forearm_roll.pos": 0.0})
    limited = ROBOT.limit_targets(goal)
    return np.radians([limited[name + ".pos"] for name in AXES])


def solve(
    grip: Grip,
    target: np.ndarray,
    preferred: np.ndarray,
    previous: np.ndarray | None,
    anchor: float,
) -> np.ndarray:
    """Solve in the pan plane. The SO-101 has no independent forearm twist."""
    bounds = LIMITS.copy()
    # Never invent wrist rotation to change which claw corner is lowest.
    bounds[3] = np.clip([min(preferred[3], 0.0), max(preferred[3], 0.0)], *LIMITS[3])
    seed = project(np.clip(preferred, *bounds.T))
    start = seed if previous is None else np.clip(previous, *bounds.T)
    if anchor >= 1:
        return seed

    # Give the downward approach more weight above the desk, where
    # changing wrist pitch to save a few mm can strand us at the guide.
    pitch_scale = 0.18 + 2.0 * ramp((0.55 - target[0]) / 0.20) * ramp(
        (target[2] - TOP) / 0.18
    )

    def cost(q: np.ndarray) -> tuple[float, np.ndarray]:
        pos, jac = grip.forward(np.r_[0.0, q])
        diff = pos - target
        error = diff * WEIGHTS
        delta = q - preferred
        tilt = PITCH @ delta
        # As a reference is reached, resolve posture ambiguities in favour
        # of the known endpoint. Else keep the last branch weakly preferred.
        posture = (0.006**2 + anchor**4 * 0.12**2) * delta
        posture[3] += 0.4**2 * delta[3]
        posture += pitch_scale**2 * tilt * PITCH
        history = 0.012**2 * (1 - anchor) * (q - start)
        value = diff @ error + delta @ posture + (q - start) @ history
        return value, 2 * (jac[:, 1:].T @ error + posture + history)

    if cost(seed)[0] < cost(start)[0]:
        initial = seed
    else:
        initial = start
    result = minimize(
        cost,
        initial,
        jac=True,
        method="SLSQP",
        bounds=bounds,
        constraints={"type": "ineq", "fun": margins},
        options={"ftol": 1e-10, "maxiter": 24},
    )
    if np.isfinite(result.x).all():
        candidate = project(result.x)
        if cost(candidate)[0] <= cost(initial)[0]:
            return candidate
    return initial


def ramp(x: float) -> float:
    x = min(1.0, max(0.0, x))
    return x * x * (3 - 2 * x)


class Mapping:
    """Leader-independent references. Pan maps separately so a sweep stays circular."""

    def __init__(self, profile: Profile):
        self.profile = profile
        near, mid, far = profile.folded, profile.working, profile.extended
        self.tuck, self.straight = endpoints()
        grip = Grip(0.0, 0.0)
        self.inner, self.outer = (
            grip.forward(np.r_[0.0, q])[0][0] for q in endpoints()
        )
        self.table_inner = vertical_grasp(ARM, TOP).radius
        self.middle = (self.inner + self.outer) / 2
        self.radius = PchipInterpolator(
            [near.reach, mid.reach, far.reach],
            [self.inner, self.middle, self.outer],
        )
        self.pan = PchipInterpolator(
            [profile.right.pan, mid.pan, profile.left.pan],
            [BOUNDS[0, 0], 0.0, BOUNDS[0, 1]],
        )
        # Keep the first 20 mm exactly 1:1. The middle knot lies between
        # the tabletop and shoulder. Above that, use the remaining lift.
        # Interpolate only the gain above 1:1, with zero derivative at 20 mm.
        self.height = PchipInterpolator(
            [0.0, 0.02, mid.height, profile.high.height],
            [
                0.0,
                0.0,
                (SHOULDER - TOP) / 2 - mid.height,
                SHOULDER - TOP + self.outer * 0.85 - profile.high.height,
            ],
        )

    def request(
        self, s: Sample, grip: Grip
    ) -> tuple[float, np.ndarray, np.ndarray, float]:
        p = self.profile
        near, mid, far = p.folded, p.working, p.extended
        pan = float(self.pan(np.clip(s.pan, p.right.pan, p.left.pan)))
        r = float(self.radius(np.clip(s.reach, near.reach, far.reach)))
        h = min(max(s.height, 0.0), p.high.height)
        z = TOP + h + float(self.height(h))
        preferred = np.array([s.lift, s.elbow, s.bend, s.roll])
        target = np.array([r, 0.0, z])
        # Distinguish a tucked elbow from simply reaching down near the base.
        bent = (s.elbow - mid.elbow) / (near.elbow - mid.elbow)
        close = ramp((mid.reach - s.reach) / (mid.reach - near.reach))
        # At maximum elbow flexion, tuck even if the handle has rotated
        # away from the position it occupied during calibration.
        tuck = ramp((bent - 0.45) / 0.55)
        fold = tuck + (1 - tuck) * ramp(bent) * close * ramp((s.height - 0.02) / 0.06)
        extend = ramp((s.reach - mid.reach) / (far.reach - mid.reach)) * ramp(
            (mid.elbow - s.elbow) / (mid.elbow - far.elbow)
        )
        extend *= ramp(1 - abs(s.height - far.height) / max(0.01, far.height - 0.02))
        anchor = fold + extend
        if anchor:
            q = self.tuck if fold else self.straight.copy()
            if extend:
                q[3] = s.roll
            target += anchor * (grip.forward(np.r_[0.0, q])[0] - target)
            preferred += anchor * (q - preferred)
        # The minimum radius at table height is much greater than at
        # the base. Compress the horizontal span gradually on descent.
        fraction = (r - self.inner) / (self.outer - self.inner)
        target[0] += (
            (1 - anchor)
            * (1 - fraction)
            * (self.table_inner - self.inner)
            * ramp(target[2] / TOP)
        )
        # When approaching the base near the tuck, give up hand tilt
        # gradually before the hard guide has to force the wrist vertical.
        down = ramp((self.middle - r) / (self.middle - self.inner) * 1.65)
        down *= ramp(bent * 2.6)
        down = max(down, tuck)
        preferred[2] += down * (-pi / 2 - PITCH @ preferred)
        preferred[3] *= 1 - down
        return pan, target, preferred, anchor


class Workspace:
    def __init__(self, handle: Handle, profile: Profile):
        self.handle = handle
        self.mapping = Mapping(profile)
        self.previous: np.ndarray | None = None
        self.clearance = 0.0
        self.requested = np.zeros(3)
        self.limits: list[str] = []

    def targets(
        self, pose: dict[str, float], direct: dict[str, float]
    ) -> dict[str, float]:
        sample = self.handle.measure(pose)
        self.clearance = sample.height
        grip = Grip(0.0, ARM.jaw_open * direct["gripper.pos"] / 100)
        pan, target, preferred, anchor = self.mapping.request(sample, grip)
        self.requested = np.array(
            [cos(pan) * target[0], sin(pan) * target[0], target[2]]
        )
        q = solve(grip, target, preferred, self.previous, anchor)
        self.previous = q
        self.limits = [
            name
            for name, v, b in zip(AXES, q, LIMITS, strict=True)
            if min(abs(v - b)) < 1e-4
        ]
        profile = self.mapping.profile
        if sample.height >= profile.high.height:
            self.limits.append("height reference")
        if not profile.folded.reach < sample.reach < profile.extended.reach:
            self.limits.append("reach reference")
        if min(abs(pan - BOUNDS[0])) < 1e-4:
            self.limits.append("pan")
        gaps = margins(q)
        if gaps[0] < 1e-4:
            self.limits.append("crank")
        if q[1] > START:
            self.limits.append("hand guide")
        goals = {
            name + ".pos": float(v) for name, v in zip(AXES, np.degrees(q), strict=True)
        }
        return ROBOT.limit_targets(
            direct
            | goals
            | {"shoulder_pan.pos": float(np.degrees(pan)), "forearm_roll.pos": 0.0}
        )
