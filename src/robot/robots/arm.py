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
from robot.arm.model import build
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

    Kamino steps the rod drive as a real loop and reports the rod's load from
    the loop's constraint; Featherstone takes the tree with the loop's masses
    lumped on and gets the reaction applied analytically.
    """

    def __init__(self, robot: Robot, **options: Any) -> None:
        self.arm = ARM
        self.springs = parts.balance(self.arm)  # shoulder, elbow k·a·b
        self._estimated_force = 0.0  # tension in the elbow rod, the load cell's reading
        super().__init__(robot, **options)
        if self.closed:
            # Each lug joint's base is its rod, whose local +X points to the lug.
            # Kamino stores its three linear reactions in the joint frame.
            layout = self.solver._model_kamino.joints
            self.lugs = []
            for name in ("elbow_flex_lug", "elbow_flex_lug2"):
                if name not in self.dof:
                    continue
                lug = self.dof[name]
                start = int(layout.kinematic_cts_offset.numpy()[lug])
                self.lugs.append(
                    (slice(start, start + 3), layout.X_Bj.numpy()[lug, 0].copy())
                )

    def _joint_forces(self, motors: np.ndarray) -> np.ndarray:
        """Every hinge's torque: the motors, the gravity springs, the rod drive."""
        q = self.state.joint_q.numpy()
        tau = super()._joint_forces(motors)
        # Zero-free-length springs: k·a·b·cos(link angle from horizontal), lifting.
        lift, elbow = self.arm.index["shoulder_lift"], self.arm.index["elbow_flex"]
        tau[lift] += self.springs[0] * math.cos(q[lift])
        on_crank = -motors[elbow] + self.springs[1] * math.cos(q[lift] - q[elbow])
        if self.closed:
            # The crank turns with the forearm: positive raises it (negative fold).
            tau[elbow], tau[self.dof["elbow_flex_crank"]] = 0.0, on_crank
        else:
            # The crank and its spring sit on the turret, driving through the rod
            # parallelogram, so their reaction skips the upper arm; a plain
            # joint would put it there.
            tau[elbow] = -on_crank
            tau[lift] += on_crank
        # Rod force from the crank torque and the crank–rod angle (the fold angle).
        drive = self.arm.joints[elbow].drive
        if drive and not self.closed:
            lever = drive.crank * math.sin(q[elbow])  # zero at the singular ends
            self._estimated_force = on_crank / lever if abs(lever) > 1e-6 else math.nan
        return tau

    @property
    def rod_force(self) -> float:
        """Axial load in newtons over both rods, positive in tension at the lugs."""
        if self.closed:
            # The multipliers act on the follower (lug), opposite to the rod.
            lambdas = self.state.joint_lambdas.numpy()
            return -float(sum(axis @ lambdas[rows] for rows, axis in self.lugs))
        return self._estimated_force

    def scalars(self) -> dict[str, float]:
        return {"rod/force": self.rod_force}


ROBOT = Robot("arm", joints(ARM), model, sim=ArmSim)
