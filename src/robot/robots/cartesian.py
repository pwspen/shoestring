"""Table-relative SO-101 control for the large arm. Metres and radians."""

from math import atan2, cos, sin

import numpy as np
from scipy.optimize import minimize
from scipy.spatial import ConvexHull

from robot.arm import fingers, grasp, hubs, integrated, tripod
from robot.arm.mesh import meshes
from robot.robots.arm import ARM, CUSHIONS, HAND, HAND_AXES, PLAY, PORTS, ROBOT
from robot.robots.desk import Plane, kinematics
from robot.robots.robot import point

# Preserve the leader gain across arm sizes. The solver limits unreachable
# targets and prioritizes height at the installed table.
SCALE = 2.6
NEAR, FAR = 0.02, 0.10
LINKS = ARM.links
UPPER = LINKS["upper_arm"].end[0]
LOWER = LINKS["forearm"].end[0]
HUB = LINKS["elbow_hub"].end[2]
SHOULDER = (
    LINKS["turret"].end[2]
    + ARM.frame.pan_rise
    + hubs.balance_mount(ARM).plate.thickness
)
if ARM.integrated:
    HUB = integrated.drive(ARM).fore_offset / 1000
    SHOULDER = -float(integrated.archive()["table"][:, 1].min())
NAMES = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")
BOUNDS = np.radians([ROBOT.joints[ROBOT.index[name]].range for name in NAMES])
# Stay on the elbow-up branch. With an offset hub the wrist reaches
# maximum extension before the elbow reaches its extension limit.
BOUNDS[2, 0] = max(BOUNDS[2, 0], atan2(HUB, LOWER))
BOUNDS[2, 1] = np.radians(ARM.stops.hand_guide[0])
TOP = PLAY.table[2]
STOP = np.radians(CUSHIONS[3].commands[0])
FOLD = np.array([0.0, 1.0, -1.0, 0.0])
PITCH = np.array([0.0, 1.0, -1.0, 1.0])
# Relative weights for squared errors. Angular scales are in metres per
# radian. Keep pan closer to the leader when the hand nears the base axis.
POSITION_WEIGHT = np.array([1.0, 1.0, 10.0]) ** 2
# With the wider wrist a direct-posture bias can swamp feasible pitch tracking.
POSTURE_WEIGHT = np.array([0.005, 0.001, 0.001, 0.001]) ** 2
PITCH_WEIGHT = 0.03**2


def height(clearance: float) -> float:
    """Integrate a smoothstep gain from 1 to SCALE, clamping below the desk."""
    span = FAR - NEAR
    u = min(1.0, max(0.0, (clearance - NEAR) / span))
    extra = span * (u**3 - 0.5 * u**4) + max(0.0, clearance - FAR)
    return max(0.0, clearance) + (SCALE - 1) * extra


def contact_geometry():
    """Convex hulls and hinge locations from the same bodies Newton uses."""
    bodies, hinges = tripod.assembly(ARM, closed=False)
    hulls = {}
    surfaces = integrated.visuals if ARM.integrated else meshes
    for name in ("hand", *(HAND_AXES if ARM.integrated else fingers.BODIES)):
        vertices = np.concatenate([m.vertices for m in surfaces(ARM, bodies[name])])
        hulls[name] = vertices[ConvexHull(vertices).vertices]
    return hulls, [h for h in hinges if h.name in HAND_AXES]


HULLS, FINGERS = contact_geometry()
DRIVE = HAND


def lowest(poses: np.ndarray) -> float:
    """Lowest vertex across the palm and all three digits, in HULLS order."""
    return float(
        min(
            point(p, hull)[:, 2].min()
            for p, hull in zip(poses, HULLS.values(), strict=True)
        )
    )


class Grip:
    """Thumb/pair midpoint and contact hulls with the three finger angles fixed."""

    def __init__(self, roll: float, openings, deviation: float = 0.0):
        self.roll = roll
        transforms = grasp.transforms(
            FINGERS, openings[:2] if ARM.integrated else DRIVE.pose(*openings)
        )
        surface = [
            origin + turn.apply(HULLS[k]) for k, (origin, turn) in transforms.items()
        ]

        def tip(name, offset):
            origin, turn = transforms[name]
            return origin + turn.apply(offset)

        tips = ROBOT.fingertips
        other = np.mean([tip(*point) for point in tips.other_tips], axis=0)
        self.mid = (tip(tips.tip, tips.tip_at) + other) / 2
        self.surface = np.vstack(surface)
        if deviation:
            c, s = cos(deviation), sin(deviation)
            turn = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            self.mid = turn @ self.mid
            self.surface = self.surface @ turn.T

    @classmethod
    def from_goal(cls, goal):
        return cls(
            np.radians(goal["forearm_roll.pos"]),
            np.radians([goal[name + ".pos"] for name in PORTS]),
            np.radians(goal["wrist_deviation.pos"]),
        )

    def forward(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Grasp XY and lowest Z. Roll precedes wrist flex, deviation is baked into the grip."""
        pan, lift, elbow, wrist = q[:4]
        roll = q[4] if len(q) == 5 else self.roll
        fore = lift - elbow
        ux, uz = UPPER * cos(lift), UPPER * sin(lift)
        fx, fz = (
            LOWER * cos(fore) - HUB * sin(fore),
            LOWER * sin(fore) + HUB * cos(fore),
        )

        def pitch(angle):
            c, s = cos(angle), sin(angle)
            return np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])

        cr, sr = cos(roll), sin(roll)
        twist = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        base = pitch(fore) @ twist
        orientation = base @ pitch(wrist)
        low = self.surface[np.argmin(self.surface @ orientation[2])]
        x, y, _ = orientation @ self.mid
        bottom = SHOULDER + uz + fz + orientation[2] @ low
        radius = ux + fx + x
        a, b = cos(pan), sin(pan)
        pos = np.array([a * radius - b * y, b * radius + a * y, bottom])
        # For each rotation use the lowest vertex for height and midpoint for XY.
        dy = np.array([[0, 0, -1], [0, 0, 0], [1, 0, 0]])
        dx = np.array([[0, 0, 0], [0, 0, -1], [0, 1, 0]])

        def derivative(matrix):
            r, lateral, _ = matrix @ self.mid
            return np.array([a * r - b * lateral, b * r + a * lateral, matrix[2] @ low])

        along = np.array([a, b, 0])
        lower = derivative(dy @ orientation) - along * fz + [0, 0, fx]
        upper = lower - along * uz + [0, 0, ux]
        columns = [[-pos[1], pos[0], 0], upper, -lower, derivative(orientation @ dy)]
        if len(q) == 5:
            columns.append(derivative(base @ dx @ pitch(wrist)))
        return pos, np.column_stack(columns)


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
        options={"ftol": 1e-12, "maxiter": 80},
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
        preferred = np.radians([direct[f"{name}.pos"] for name in NAMES])
        start = self.previous
        if start is None:
            start = preferred
        grip = Grip.from_goal(direct)
        self.previous = solve(grip, target, preferred, start)
        return direct | {
            f"{name}.pos": float(angle)
            for name, angle in zip(NAMES, np.degrees(self.previous), strict=True)
        }
