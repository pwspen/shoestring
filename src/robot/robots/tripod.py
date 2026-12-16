"""Kinematic arm variant with independently addressed spring-open digits."""

import math

from robot.arm import tripod
from robot.arm.model import build, loop_q
from robot.robots.arm import ARM, CUSHIONS, joints
from robot.robots.robot import Actuator, Fingertips, Joint, Robot
from robot.sim import SimBus


def model(payload=0.0, closed=True, device="cpu", extra=None):
    return build(ARM, payload, closed, device, extra, three_finger=True)


def limits(goal):
    result = goal.copy()
    for joint in ROBOT.joints:
        key = joint.name + ".pos"
        lo, hi = joint.range
        result[key] = max(lo, min(hi, goal[key]))
    # Avoid the claw-specific deep-fold guidance and respect the crank stop.
    result["elbow_flex.pos"] = min(
        result["elbow_flex.pos"],
        ARM.stops.hand_guide[0],
        result["shoulder_lift.pos"] - CUSHIONS[3].commands[0],
    )
    return result


class TripodSim(SimBus):
    def __init__(self, robot, *, solver="kinematic", **kwargs):
        if solver != "kinematic":
            raise ValueError("Tripod supports only kinematic simulation")
        super().__init__(robot, solver=solver, **kwargs)

    def _close_loops(self, q):
        for name, angle in loop_q(ARM, {k: q[i] for k, i in self.dof.items()}).items():
            q[self.dof[name]] = angle

    def scalars(self):
        q = self.state.joint_q.numpy()
        line, forces = tripod.pulls(
            ARM,
            q[self.dof["wrist_flex"]],
            q[self.dof["wrist_deviation"]],
            [q[self.dof[name]] for name in tripod.DIGITS],
        )
        return {
            f"takeup_mm/{name}": float(v * 1000)
            for name, v in zip(tripod.CHANNELS, line, strict=True)
        } | {
            f"unloaded_N/{name}": float(v)
            for name, v in zip(tripod.CHANNELS[::2], forces, strict=True)
        }


# Joint metadata drives the kinematic sweep. No torque control or load estimate.
servo = ARM.motors["sts3215"]
drive = Actuator(servo.peak, servo.continuous, servo.speed, plot_load=False)
tilt = ARM.tripod.tilt
ROBOT = Robot(
    "tripod",
    (
        *joints(ARM)[: ARM.index["wrist_flex"]],
        Joint("wrist_flex", drive, (-tilt, tilt)),
        Joint("wrist_deviation", drive, (-tilt, tilt)),
        *(
            Joint(name, drive, (0.0, math.degrees(ARM.jaw_open)))
            for name in tripod.DIGITS
        ),
    ),
    model,
    Fingertips("thumb", ARM.claw_tip, ("index", (ARM.claw_tip[0], ARM.claw.offset, 0))),
    sim=TripodSim,
    solver="kinematic",
    limit_targets=limits,
)
