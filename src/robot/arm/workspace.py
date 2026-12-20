"""Fixed physical task grid and drive-limited performance at rest.

All arrays of samples follow the order of the True entries in GridMask.valid.
Torques and sensitivities use the six drive outputs, including half lift minus
fold for the elbow. Directional columns are +X, +Y, +Z, -X, -Y, -Z in the base frame.
"""

import math
from dataclasses import dataclass, replace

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


@dataclass(frozen=True)
class Assist:
    """Reachable interval of signed spring torque for each drive in N·m."""

    low: np.ndarray
    high: np.ndarray

    def effort(self, demand: np.ndarray) -> np.ndarray:
        """Least absolute motor effort per axis for this particular load."""
        return demand - np.clip(demand, self.low, self.high)

    @classmethod
    def fixed(cls, torque: np.ndarray) -> "Assist":
        return cls(torque, torque)


def travel(
    slide: balance.Slide, angle: float, step: float = 0.002
) -> tuple[float, float]:
    """Sample both ways from datum, retaining interior and reversed extrema.

    Follow only the connected taut range the screw can traverse under load.
    Between samples the taut cable model is continuous, so the interval
    includes every torque between the sampled minimum and maximum.
    """
    datum = slide.pull(angle)
    if datum.tension <= 0:
        raise ValueError("slack balance cable at datum")
    low = high = datum.torque
    stall = slide.drive.torque_curve[0][1]
    for end in slide.limits:
        delta = end - slide.height
        count = math.ceil(abs(delta) / step)
        # Only the sign of target minus height matters to shaft_torque.
        # Keep the simulation slide untouched while following each direction.
        moving = replace(slide, target=end)
        if abs(moving.shaft_torque(datum)) >= stall:
            continue
        for i in range(1, count + 1):
            pull = slide.pull(angle, slide.height + delta * i / count)
            if pull.tension <= 0 or abs(moving.shaft_torque(pull)) >= stall:
                break
            low = min(low, pull.torque)
            high = max(high, pull.torque)
    return low, high


def active(slides: tuple[balance.Slide, balance.Slide], pose: metrics.Pose) -> Assist:
    low = np.zeros_like(pose.weight)
    high = np.zeros_like(pose.weight)
    for i, (slide, angle) in enumerate(
        zip(slides, (pose.lift, pose.lift - pose.fold), strict=True), 1
    ):
        if i == 2:
            continue
        values = [travel(slide, q) for q in np.ravel(np.radians(angle))]
        bounds = np.asarray(values).reshape((*low.shape[:-1], 2))
        low[..., i], high[..., i] = bounds[..., 0], bounds[..., 1]
    return Assist(low, high)


@dataclass
class Study:
    mask: GridMask
    mass: np.ndarray
    cases: dict[str, Performance]
    fixed: np.ndarray
    active: Assist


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

    # Both layouts use virtual limits. Retain the command margins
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


def ceilings(demand: np.ndarray, slope: np.ndarray, limits: np.ndarray, assist: Assist):
    """Intersect drive budgets for each direction, starting at a feasible hold.

    The positive crossing is at rated + high, the negative at -rated + low.
    A fixed setting has equal upper and lower spring torque.
    """
    edge = np.where(slope > 0, assist.high[..., None, :], assist.low[..., None, :])
    room = limits - np.sign(slope) * (demand[..., None, :] - edge)
    bounds = np.divide(
        room, abs(slope), out=np.full_like(slope, np.inf), where=abs(slope) > 1e-12
    )
    limiting = np.argmin(bounds, axis=-1)
    maximum = np.min(bounds, axis=-1)
    feasible = (abs(assist.effort(demand)) <= limits).all(axis=-1, keepdims=True)
    return np.where(feasible, maximum, np.nan), limiting


def evaluate(pose: metrics.Pose, arm: Arm, assist: Assist) -> Performance:
    """Equilibrate for static loads. Freeze the empty trim before acceleration."""
    demand = pose.hold()
    empty = assist.effort(demand)
    frozen = Assist.fixed(demand - empty)
    inverse = np.linalg.inv(pose.jacobian[:, :, :3])
    # Drive-to-joint torque conversion is its own inverse.
    joint = metrics.drives(empty)
    residual = np.linalg.norm((joint[:, :3, None] * inverse).sum(axis=1), axis=-1)
    # Include the reaction torques at the restrained wrist.
    force = metrics.drives(pose.jacobian)
    acceleration = metrics.drives((pose.inertia[:, :, :3] @ inverse).swapaxes(-2, -1))
    rated, peak = np.array([parts.torque_limits(arm, j) for j in arm.joints[:-1]]).T

    def budget(limits):
        maximum, limiting = ceilings(
            demand, np.concatenate((force, -force), axis=1), limits, assist
        )
        accel, _ = ceilings(
            demand,
            np.concatenate((acceleration, -acceleration), axis=1),
            limits,
            frozen,
        )
        return Budget(
            (abs(empty) <= limits).all(axis=-1),
            maximum[:, 2] / metrics.G,
            limiting[:, 2],
            maximum,
            accel,
        )

    def heat(kg):
        effort = assist.effort(pose.hold(kg))
        return np.max((effort / rated) ** 2, axis=-1)

    return Performance(budget(rated), budget(peak), residual, heat(0), heat(1))


def study(model: metrics.Assembly, grid: Grid = Grid()) -> dict[str, Study]:
    arm = model.arm
    slides = balance.slides(arm)
    result = {}
    for name, downward in (("Neutral", False), ("Downward", True)):
        mask, pose = samples(model, grid, downward)
        fixed = metrics.assistance(slides, pose.lift, pose.fold)
        adjustable = active(slides, pose)
        modes = {
            "Unassisted": Assist.fixed(np.zeros_like(fixed)),
            "Fixed": Assist.fixed(fixed),
            "Active": adjustable,
        }
        result[name] = Study(
            mask,
            pose.apparent(),
            {label: evaluate(pose, arm, mode) for label, mode in modes.items()},
            fixed,
            adjustable,
        )
    return result
