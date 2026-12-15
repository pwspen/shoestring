"""Table-relative SO-101 control for the large arm. Metres and radians."""

from math import cos, sin

import numpy as np
from scipy.optimize import minimize
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from robot.arm import hubs, parts
from robot.arm.mesh import meshes
from robot.robots import so101
from robot.robots.arm import ARM, CUSHIONS, PLAY, ROBOT
from robot.robots.desk import Plane, kinematics
from robot.robots.robot import point

# Slightly inside the reach ratio (about 1.2 m / 0.45 m) to leave room to
# descend to the table at extension.
SCALE = 2.6
NEAR, FAR = 0.02, 0.10
LINKS = ARM.links
UPPER = LINKS["upper_arm"].end[0]
LOWER = LINKS["forearm"].end[0]
HUB = LINKS["elbow_hub"].end[2]
SHOULDER = LINKS["turret"].end[2] + hubs.balance_mount(ARM).plate.thickness
NAMES = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")
BOUNDS = np.radians([ROBOT.joints[ROBOT.index[name]].range for name in NAMES])
TOP = PLAY.table[2]
STOP = np.radians(CUSHIONS[3].commands[0])
FOLD = np.array([0.0, 1.0, -1.0, 0.0])
PITCH = np.array([0.0, 1.0, -1.0, 1.0])
# Relative weights for squared errors. Angular scales are in metres per
# radian. Keep pan closer to the leader when the hand nears the base axis.
POSITION_WEIGHT = np.array([1.0, 1.0, 10.0]) ** 2
POSTURE_WEIGHT = np.array([0.035, 0.005, 0.005, 0.005]) ** 2
PITCH_WEIGHT = 0.18**2


def height(clearance: float) -> float:
    """Integrate a smoothstep gain from 1 to SCALE, clamping below the desk."""
    span = FAR - NEAR
    u = min(1.0, max(0.0, (clearance - NEAR) / span))
    extra = span * (u**3 - 0.5 * u**4) + max(0.0, clearance - FAR)
    return max(0.0, clearance) + (SCALE - 1) * extra


def contact_vertices(name: str) -> np.ndarray:
    """Only hull vertices of the simulated claw can touch a plane first."""
    solids = parts.solids(ARM, ARM.links[name])
    vertices = np.concatenate([mesh.vertices for mesh in meshes(ARM, solids)])
    return vertices[ConvexHull(vertices).vertices]


HAND, JAW = contact_vertices("hand"), contact_vertices("jaw")
MIRROR = np.array([1.0, -1.0, 1.0])
OPPOSITE = JAW * MIRROR


def lowest(hand: np.ndarray, jaw: np.ndarray, opposite: np.ndarray) -> float:
    """Lowest claw vertex from the three Newton body poses."""
    return float(
        min(
            point(hand, HAND)[:, 2].min(),
            point(jaw, JAW)[:, 2].min(),
            point(opposite, OPPOSITE)[:, 2].min(),
        )
    )


class Grip:
    """Hand points after wrist roll and jaw opening, before pitch and pan."""

    def __init__(self, roll: float, opening: float):
        hinge = np.array(ARM.claw_hinge(1))
        turn = Rotation.from_euler("x", roll)
        jaw = Rotation.from_euler("z", opening)
        tip = hinge + jaw.apply(ARM.claw_tip)
        self.mid = np.array([tip[0], 0.0, 0.0])
        finger = hinge + jaw.apply(JAW)
        self.surface = turn.apply(np.vstack((HAND, finger, finger * MIRROR)))

    def forward(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Grasp x,y and lowest z, with their Jacobian. Forearm roll is zero."""
        pan, lift, elbow, wrist = q[:4]
        fore = lift - elbow
        pitch = fore + wrist
        c, s = cos(pitch), sin(pitch)
        ux, uz = UPPER * cos(lift), UPPER * sin(lift)
        fx, fz = (
            LOWER * cos(fore) - HUB * sin(fore),
            LOWER * sin(fore) + HUB * cos(fore),
        )
        x, y, z = self.mid
        radius = ux + fx + c * x - s * z
        # Workspace IK varies roll too. Rotate the vertical direction into
        # the hand frame to avoid rebuilding the claw hull each iteration.
        surface = self.surface
        if len(q) == 5:
            cr, sr = cos(q[4]), sin(q[4])
            z_roll = sr * surface[:, 1] + cr * surface[:, 2]
            i = np.argmin(s * surface[:, 0] + c * z_roll)
            x_low, y_low, z_low = surface[i]
            low = (x_low, y_low, z_roll[i])
            droll = c * (cr * y_low - sr * z_low)
        else:
            low = surface[np.argmin(s * surface[:, 0] + c * surface[:, 2])]
        bottom = SHOULDER + uz + fz + s * low[0] + c * low[2]
        a, b = cos(pan), sin(pan)
        pos = np.array([a * radius - b * y, b * radius + a * y, bottom])
        # Derivatives of radial reach and bottom height with respect to
        # lift, elbow and wrist. Only the lowest corner contributes to dz.
        dr = -s * x - c * z
        dz = c * low[0] - s * low[2]
        radial = np.array([dr - uz - fz, fz - dr, dr])
        jac = np.array(
            [
                [-pos[1], *(a * radial)],
                [pos[0], *(b * radial)],
                [0.0, ux + fx + dz, -fx - dz, dz],
            ]
        )
        if len(q) == 5:
            jac = np.column_stack((jac, [0.0, 0.0, droll]))
        return pos, jac


def solve(
    grip: Grip, target: np.ndarray, preferred: np.ndarray, start: np.ndarray
) -> np.ndarray:
    """Constrained least squares. Prefer clearance, then XY and pitch, with
    a weak pull toward direct joint mapping to resolve ambiguous postures."""

    def cost(q: np.ndarray) -> tuple[float, np.ndarray]:
        pos, jac = grip.forward(q)
        error = pos - target
        weighted = error * POSITION_WEIGHT
        delta = q - preferred
        tilt = PITCH @ delta
        posture = delta * POSTURE_WEIGHT
        value = error @ weighted + PITCH_WEIGHT * tilt**2 + delta @ posture
        gradient = jac.T @ weighted + PITCH_WEIGHT * tilt * PITCH + posture
        return value, 2 * gradient

    result = minimize(
        cost,
        start,
        jac=True,
        method="SLSQP",
        bounds=BOUNDS,
        constraints={
            "type": "ineq",
            "fun": lambda q: FOLD @ q - STOP,
            "jac": lambda q: FOLD,
        },
        options={"ftol": 1e-10, "maxiter": 24},
    )
    # On a difficult target keep the best feasible improvement, never send
    # a nonfinite iterate or ask for motion through the crank stop.
    q = np.clip(result.x, *BOUNDS.T)
    q[2] = min(q[2], q[1] - STOP)
    return q if np.isfinite(q).all() and cost(q)[0] <= cost(start)[0] else start


class Cartesian:
    def __init__(self, desk: Plane):
        self.desk = desk
        self.kin = kinematics()
        self.previous: np.ndarray | None = None
        self.clearance = 0.0

    def targets(
        self, pose: dict[str, float], direct: dict[str, float]
    ) -> dict[str, float]:
        handle, surface = self.kin.grip(pose)
        self.clearance = self.desk.clearance(surface)
        target = np.array(
            [SCALE * handle[0], SCALE * handle[1], TOP + height(self.clearance)]
        )
        preferred = np.array([so101.aligned(name, pose[name]) for name in NAMES])
        start = self.previous
        if start is None:
            start = np.radians([direct[f"{name}.pos"] for name in NAMES])
        grip = Grip(
            np.radians(direct["wrist_roll.pos"]),
            ARM.jaw_open * direct["gripper.pos"] / 100,
        )
        self.previous = solve(grip, target, preferred, start)
        return ROBOT.limit_targets(
            direct
            | {"forearm_roll.pos": 0.0}
            | {
                f"{name}.pos": float(angle)
                for name, angle in zip(NAMES, np.degrees(self.previous), strict=True)
            }
        )
