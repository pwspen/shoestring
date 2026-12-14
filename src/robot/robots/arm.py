"""The next arm (robot.arm, hardware/arm.md) as a robot: its joints and
actuators from arm.toml, its Newton model, and the simulator additions no other
robot has: the two gravity-balance springs and the elbow's rod parallelogram.
No live driver yet; its motors' CAN and serial buses aren't built.
"""

# Newton types its arrays Optional and Kamino's layout is private; the calls
# here follow its examples.
# pyright: reportOptionalMemberAccess=false, reportAttributeAccessIssue=false

import math
from typing import TYPE_CHECKING, Any

import numpy as np

from robot.arm import parts, spec
from robot.arm.model import build, loop_q
from robot.robots.robot import Actuator, Joint, Robot
from robot.sim import SimBus

if TYPE_CHECKING:
    import newton

ARM = spec.load()


def joints(arm: spec.Arm) -> tuple[Joint, ...]:
    """The spec's joints in dashboard units: degrees, the gripper in % open."""
    out = []
    for j in arm.joints:
        motor = arm.motors[j.motor]
        actuator = Actuator(
            peak=motor.peak * j.ratio,
            continuous=motor.continuous * j.ratio,
            speed=motor.speed / j.ratio,
            stiffness=arm.arm.series_stiffness * j.ratio**2 if j.series else None,
            ratio=j.ratio,
            counts=4096 / math.tau * j.ratio,
            coupled=j.coupled,
        )
        if j.name == "gripper":
            out.append(Joint(j.name, actuator, (0.0, 100.0), gain=100 / arm.jaw_open))
        else:
            out.append(Joint(j.name, actuator, j.range))
    return tuple(out)


def model(
    payload: float = 0.0, closed: bool = False, device: str = "cpu"
) -> "newton.Model":
    return build(ARM, payload, closed, device)


class ArmSim(SimBus):
    """SimBus plus what the arm's drivetrain does beyond its motors.

    Kamino closes all four rods and reads each lug's constraint reaction.
    Featherstone takes the tree with the loop's masses
    lumped on and gets the reaction applied analytically.
    Kinematic poses the rods from the elbow and lift angles alone.
    """

    def __init__(self, robot: Robot, **options: Any) -> None:
        self.arm = ARM
        options.setdefault("solver", robot.solver)
        super().__init__(robot, **options)
        self.lift_balance, self.crank_x, self.crank_z = parts.gravity_moments(
            self.arm, closed=self.closed
        )
        self._crank_torque = 0.0
        if self.closed and not self.kinematic:
            # Each lug joint's base is its rod, whose local +X points to the lug.
            # Kamino stores its three linear reactions in the joint frame.
            layout = self.solver._model_kamino.joints
            self.lugs = []
            for name in self.dof:
                if not name.startswith("elbow_flex_lug"):
                    continue
                lug = self.dof[name]
                start = int(layout.kinematic_cts_offset.numpy()[lug])
                self.lugs.append(
                    (slice(start, start + 3), layout.X_Bj.numpy()[lug, 0].copy())
                )

    def _close_loops(self, q: np.ndarray) -> None:
        chain = {name: float(q[i]) for name, i in self.dof.items()}
        for name, angle in loop_q(self.arm, chain).items():
            q[self.dof[name]] = angle

    def _joint_forces(self, motors: np.ndarray) -> np.ndarray:
        """Every hinge's torque: the motors, the gravity springs, the rod drive."""
        q = self.state.joint_q.numpy()
        tau = super()._joint_forces(motors)
        # Zero-free-length springs: k·a·b·cos(link angle from horizontal), lifting.
        lift, elbow = self.arm.index["shoulder_lift"], self.arm.index["elbow_flex"]
        tau[lift] += self.lift_balance * math.cos(q[lift])
        angle = q[lift] - q[elbow]
        on_crank = (
            -motors[elbow]
            + self.crank_x * math.cos(angle)
            - self.crank_z * math.sin(angle)
        )
        self._crank_torque = float(on_crank)
        if self.closed:
            # The crank turns with the forearm: positive raises it (negative fold).
            tau[elbow], tau[self.dof["elbow_flex_crank"]] = 0.0, on_crank
        else:
            # The crank and its spring sit on the turret, driving through the rod
            # parallelogram, so their reaction skips the upper arm; a plain
            # joint would put it there.
            tau[elbow] = -on_crank
            tau[lift] += on_crank
        return tau

    @property
    def rod_forces(self) -> tuple[float, ...]:
        """N, tension positive. Rigid redundant reactions depend on the solver."""
        if self.closed:
            lambdas = self.state.joint_lambdas.numpy()
            return tuple(-float(axis @ lambdas[rows]) for rows, axis in self.lugs)
        # Minimum-norm split for the optional tree approximation.
        levers = self.levers()
        denom = sum(a * a for a in levers)
        return tuple(self._crank_torque * a / denom for a in levers)

    def levers(self) -> tuple[float, ...]:
        q = self.state.joint_q.numpy()
        return self.arm.drive.arms(float(q[self.dof["elbow_flex"]]))

    def scalars(self) -> dict[str, float]:
        if self.kinematic:  # no dynamics, no rod forces
            return {}
        loads = self.rod_forces
        values = {
            f"rod/{name}/force": f for name, f in zip(("A-", "A+", "B-", "B+"), loads)
        }
        values["rod/torque"] = sum(f * a for f, a in zip(loads, self.levers()))
        return values


ROBOT = Robot("arm", joints(ARM), model, sim=ArmSim, solver="kamino")
