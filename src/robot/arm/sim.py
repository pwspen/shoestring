"""The arm of params.py simulated in Newton behind the fake-bus interface the
control loop and dashboard already speak (see control/demo.py).

On top of the rigid bodies: GIM8108 position loops clipped at peak torque, the
two gravity-balance springs, STS3215 horns moving at servo speed through their
series springs (and back-driven when they stall), and the wrist roll tendon
wrapping the pitch axis. A Newton viewer, if given, gets the bodies and each
joint's torque and spring deflection every frame.
"""

# Newton types its arrays Optional/float32 and `contacts` non-Optional; the
# calls here follow its examples. warp's config module is untyped.
# pyright: reportOptionalMemberAccess=false, reportArgumentType=false
# pyright: reportAttributeAccessIssue=false

import math
import time
from collections.abc import Callable
from typing import Any

import warp as wp

wp.config.log_level = wp.LOG_WARNING  # set before newton starts warp: no banner

import newton
import numpy as np

from robot.arm import parts, spec
from robot.arm.model import build
from robot.control.demo import CONSTANT

DT = 1e-3  # physics step
MAX_LAG = 0.1  # seconds of wall clock caught up per read, so a pause doesn't spiral
KP, KD = 60.0, 3.0  # GIM8108 driver position loop, N·m/rad and N·m·s/rad (est)
COUNTS = 4096 / math.tau  # STS3215 encoder steps per radian

Targets = Callable[[float], dict[str, float]]


def to_units(arm: spec.Arm, joint: spec.Joint, angle: float) -> float:
    """Dashboard units for a joint angle: degrees, or % open for the gripper.

    A plain float, since the snapshot is sent as JSON.
    """
    if joint.name == "gripper":
        return float(100 * angle / arm.jaw_open)
    return math.degrees(angle)


def to_angle(arm: spec.Arm, joint: spec.Joint, value: float) -> float:
    if joint.name == "gripper":
        return arm.jaw_open * value / 100
    return math.radians(value)


def sweep(arm: spec.Arm) -> Targets:
    """A fake leader slowly sweeping each joint over 80 % of its range."""

    def targets(t: float) -> dict[str, float]:
        out = {}
        for i, joint in enumerate(arm.joints):
            swing = math.radians(0.4 * (joint.range[1] - joint.range[0]))
            angle = joint.centre + swing * math.sin(t * (0.15 + 0.07 * i) + i)
            out[f"{joint.name}.pos"] = to_units(arm, joint, angle)
        return out

    return targets


class SimBus:
    def __init__(
        self,
        arm: spec.Arm | None = None,
        payload: float = 0.0,
        viewer: newton.viewer.ViewerBase | None = None,
        targets: Targets | None = None,
    ) -> None:
        self.arm = arm or spec.load()
        self.joints = list(self.arm.joints)
        self.motor = [self.arm.motors[joint.motor] for joint in self.joints]
        self.motors = {joint.name: i + 1 for i, joint in enumerate(self.joints)}
        self.springs = parts.balance(self.arm)  # shoulder, elbow k·a·b
        self.model = build(self.arm, payload)
        self.solver = newton.solvers.SolverFeatherstone(self.model)
        self.state, self._next = self.model.state(), self.model.state()
        self.control = self.model.control()
        newton.eval_fk(self.model, self.model.joint_q, self.model.joint_qd, self.state)
        self.goal = self.model.joint_q.numpy().astype(float)
        self.horn = self.goal.copy()  # servo horns, in joint space
        self.torque = np.zeros_like(self.goal)
        self.deflection = np.zeros_like(self.goal)  # series spring, servo side
        self.time = 0.0
        self._clock: float | None = None
        self.viewer, self.targets = viewer, targets or sweep(self.arm)
        if viewer:
            viewer.set_model(self.model)

    def _motors(self, dt: float) -> np.ndarray:
        """Each actuator's torque at its joint, in joint space."""
        q, qd = self.state.joint_q.numpy(), self.state.joint_qd.numpy()
        tau = np.zeros_like(self.goal)
        for i, joint in enumerate(self.joints):
            peak = self.motor[i].peak * joint.ratio
            if not joint.series:
                tau[i] = KP * (self.goal[i] - q[i]) - KD * qd[i]
            else:
                # The tendon's angle at the joint; the roll loop also winds with pitch.
                wrap = q[self.arm.index[joint.coupled]] if joint.coupled else 0.0
                cable, target = q[i] + wrap, self.goal[i] + wrap
                step = self.motor[i].speed / joint.ratio * dt
                self.horn[i] += min(max(target - self.horn[i], -step), step)
                stiffness = self.arm.arm.series_stiffness * joint.ratio**2
                tau[i] = stiffness * (self.horn[i] - cable)
                if abs(tau[i]) > peak:  # stalled: the load winds the horn back
                    tau[i] = math.copysign(peak, tau[i])
                    self.horn[i] = cable + tau[i] / stiffness
                self.deflection[i] = (self.horn[i] - cable) * joint.ratio
            tau[i] = min(max(tau[i], -peak), peak)
        return tau

    def _joint_forces(self, motors: np.ndarray) -> np.ndarray:
        q = self.state.joint_q.numpy()
        tau = motors.copy()
        # Zero-free-length springs: k·a·b·cos(link angle from horizontal), lifting.
        lift, elbow = self.arm.index["shoulder_lift"], self.arm.index["elbow_flex"]
        tau[lift] += self.springs[0] * math.cos(q[lift])
        tau[elbow] -= self.springs[1] * math.cos(q[lift] - q[elbow])
        # The elbow's motor and spring sit on the turret, driving through the rod
        # parallelogram, so their reaction skips the upper arm; a plain joint
        # would put it there.
        tau[lift] -= tau[elbow]
        return tau

    def step(self, dt: float = DT) -> None:
        self.torque = self._motors(dt)
        forces = self._joint_forces(self.torque)
        self.control.joint_f.assign(forces.astype(np.float32))
        self.state.clear_forces()
        self.solver.step(self.state, self._next, self.control, None, dt)
        self.state, self._next = self._next, self.state
        self.time += dt

    def positions(self) -> dict[str, float]:
        q = self.state.joint_q.numpy()
        return {
            f"{j.name}.pos": to_units(self.arm, j, q[i])
            for i, j in enumerate(self.joints)
        }

    def read(self) -> tuple[dict[str, float], dict[str, float]]:
        """Catch the physics up with the wall clock, then report like a bus."""
        now = time.perf_counter()
        self._clock = max(self._clock or now, now - MAX_LAG)
        while self._clock + DT <= now:
            self.step()
            self._clock += DT
        self._render()
        return self.positions(), self.targets(self.time)

    def send(self, goal: dict[str, float]) -> dict[str, float]:
        for i, joint in enumerate(self.joints):
            self.goal[i] = to_angle(self.arm, joint, goal[f"{joint.name}.pos"])
        return goal

    def sync_read(self, data_name: str, *, normalize: bool = True) -> dict[str, Any]:
        """STS3215-style raw registers; load is % of peak, the limit continuous."""
        qd = self.state.joint_qd.numpy()
        values: dict[str, Any] = {}
        for i, joint in enumerate(self.joints):
            motor = self.motor[i]
            load = int(1000 * self.torque[i] / (motor.peak * joint.ratio))
            limit = int(1000 * motor.continuous / motor.peak)
            values[joint.name] = {
                "Present_Load": load,
                "Present_Current": abs(load) // 2,
                "Present_Temperature": 35,
                "Present_Velocity": int(qd[i] * joint.ratio * COUNTS),
                "Torque_Limit": limit,
                "Max_Torque_Limit": limit,
                "Status": 32 if abs(load) >= limit else 0,  # saturated
            }.get(data_name, CONSTANT.get(data_name, 0))
        return values

    def _render(self) -> None:
        if not self.viewer:
            return
        self.viewer.begin_frame(self.time)
        self.viewer.log_state(self.state)
        for i, joint in enumerate(self.joints):
            self.viewer.log_scalar(f"torque/{joint.name}", float(self.torque[i]))
            if joint.series:
                deflection = math.degrees(self.deflection[i])
                self.viewer.log_scalar(f"deflection/{joint.name}", deflection)
        self.viewer.end_frame()
