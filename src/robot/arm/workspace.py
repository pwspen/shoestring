"""Fixed physical task grid and drive-limited performance at rest.

All arrays of samples follow the order of the True entries in GridMask.valid.
Torques and sensitivities use the six drive outputs, including absolute crank
elevation. Directional columns are +X, +Y, +Z, -X, -Y, -Z in the base frame.
"""

from dataclasses import dataclass

import numpy as np

from robot.arm import balance, metrics, parts, stops
from robot.arm.spec import Arm


@dataclass(frozen=True)
class Grid:
    columns: int = 60
    rows: int = 40
    step: float = 0.02

    def centres(self):
        return np.meshgrid(
            (np.arange(self.columns) + 0.5) * self.step,
            (np.arange(self.rows) + 0.5) * self.step,
        )


@dataclass
class GridMask:
    grid: Grid
    reachable: np.ndarray
    valid: np.ndarray


@dataclass
class Budget:
    empty_ok: np.ndarray
    payload: np.ndarray
    limiting: np.ndarray
    force: np.ndarray
    acceleration: np.ndarray

    def area(self, grid: Grid, kg: float) -> float:
        return np.count_nonzero(self.empty_ok & (self.payload >= kg)) * grid.step**2


@dataclass
class Performance:
    rated: Budget
    brief: Budget
    imbalance: np.ndarray
    heat_empty: np.ndarray
    heat_loaded: np.ndarray


@dataclass
class Study:
    mask: GridMask
    mass: np.ndarray
    cases: dict[str, Performance]


def samples(
    model: metrics.Assembly, grid: Grid, downward: bool
) -> tuple[GridMask, metrics.Pose]:
    """Separate hard reach limits from guide, cushion and singularity exclusions."""
    arm = model.arm
    x, z = grid.centres()
    lift, fold, pitch = model.angles(x, z, downward=downward)

    def within(q, limits):
        return (q >= limits[0]) & (q <= limits[1])

    up, elbow, flex = [
        arm.joints[arm.index[k]].range
        for k in ("shoulder_lift", "elbow_flex", "wrist_flex")
    ]
    reachable = (
        within(lift, up)
        & within(fold, elbow)
        & within(pitch, flex)
        & (lift - fold >= arm.drive.crank_min)
    )

    # The rear study has no physical elbow stops. Retain the command margins
    # and the same progressively shrinking pitch interval as the simulator.
    _, shoulder, pivot, crank = stops.cushions(arm)
    start, end = arm.stops.hand_guide
    free = np.clip((end - fold) / (end - start), 0, 1)
    target = fold - lift - 90
    guided = within(pitch, tuple(target + free * (limit - target) for limit in flex))
    valid = (
        reachable
        & within(lift, shoulder.commands)
        & within(fold, pivot.commands)
        & (lift - fold >= crank.commands[0])
        & guided
    )
    pose = model.pose(lift[valid], fold[valid], pitch[valid])
    # A locked wrist needs three independent axes to prescribe a tip path.
    nonsingular = np.abs(np.linalg.det(pose.jacobian[..., :3])) > 1e-9
    if not nonsingular.all():
        valid[valid] = nonsingular
        pose = model.pose(lift[valid], fold[valid], pitch[valid])
    return GridMask(grid, reachable, valid), pose


def ceilings(torque: np.ndarray, slope: np.ndarray, limits: np.ndarray):
    """First positive crossing of ±limit from a feasible hold for each direction.

    Shape is samples × directions × drives. A negative sensitivity runs
    toward the negative limit, even if the spring is already pulling back.
    """
    room = limits - np.sign(slope) * torque[:, None, :]
    bounds = np.divide(
        room, abs(slope), out=np.full_like(slope, np.inf), where=abs(slope) > 1e-12
    )
    limiting = np.argmin(bounds, axis=-1)
    maximum = np.min(bounds, axis=-1)
    maximum[(abs(torque) > limits).any(axis=-1)] = np.nan
    return maximum, limiting


def evaluate(
    pose: metrics.Pose, arm: Arm, slides: tuple[balance.Slide, balance.Slide] | None
) -> Performance:
    """Capacity for a batch of poses, starting empty with all wrist joints held."""
    joint = pose.weight.copy()
    if slides:
        assist = metrics.assistance(slides, pose.lift, pose.fold)
        # The crank spring applies opposite moments in lift and relative fold.
        joint[:, 1] -= assist[:, 1] + assist[:, 2]
        joint[:, 2] += assist[:, 2]
    torque = metrics.drives(joint)
    inverse = np.linalg.inv(pose.jacobian[:, :, :3])
    residual = np.linalg.norm((joint[:, :3, None] * inverse).sum(axis=1), axis=-1)
    # Motor torque per N of tip force and per m/s² of prescribed tip acceleration.
    # Retain the wrist reaction rows of M even though only the first three axes move.
    force = metrics.drives(pose.jacobian)
    acceleration = metrics.drives((pose.inertia[:, :, :3] @ inverse).swapaxes(-2, -1))
    slopes = np.concatenate((force, -force, acceleration, -acceleration), axis=1)
    rated, peak = np.array([parts.torque_limits(arm, j) for j in arm.joints[:-1]]).T

    def budget(limits):
        maximum, limiting = ceilings(torque, slopes, limits)
        return Budget(
            (abs(torque) <= limits).all(axis=-1),
            maximum[:, 2] / metrics.G,
            limiting[:, 2],
            maximum[:, :6],
            maximum[:, 6:],
        )

    def heat(kg):
        return np.max(((torque + kg * metrics.G * force[:, 2]) / rated) ** 2, axis=-1)

    return Performance(budget(rated), budget(peak), residual, heat(0), heat(1))


def study(model: metrics.Assembly, base: Arm, grid: Grid = Grid()) -> dict[str, Study]:
    arm = model.arm
    slides = {
        "No springs": None,
        "As drawn": balance.slides(arm),
        "Retuned": metrics.retune(arm, base),
    }
    result = {}
    for name, downward in (("Neutral", False), ("Downward", True)):
        mask, pose = samples(model, grid, downward)
        result[name] = Study(
            mask,
            pose.apparent(),
            {label: evaluate(pose, arm, pair) for label, pair in slides.items()},
        )
    return result
