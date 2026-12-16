"""The next arm (robot.arm, hardware/arm.md) as a robot: its joints and
actuators from arm.toml, its Newton model, and the simulator additions no other
robot has: the two gravity-balance springs and the elbow's rod parallelogram.
No live driver yet; its motors' CAN and serial buses aren't built.
"""

# Newton types its arrays Optional and Kamino's layout is private; the calls
# here follow its examples.
# pyright: reportOptionalMemberAccess=false, reportAttributeAccessIssue=false

import math
from typing import Any

import newton
import numpy as np
import warp as wp

from robot.arm import balance, parts, spec, stops
from robot.arm.model import build, loop_q
from robot.control.settings import Settings
from robot.play.twin import TwinView
from robot.robots.damping import (
    JOINT_TO_MOTOR,
    MODEL_PERIOD,
    STALE,
    CommandMotion,
    Inertia,
    damping_matrix,
)
from robot.robots.robot import Actuator, Extra, Fingertips, Joint, Play, Robot
from robot.sim import KP, SimBus

ARM = spec.load()
CUSHIONS = stops.cushions(ARM)


def joints(arm: spec.Arm) -> tuple[Joint, ...]:
    """The spec's joints in dashboard units: degrees, the gripper in % open."""
    out = []
    travel = dict(
        zip(
            ("shoulder_pan", "shoulder_lift", "elbow_flex"),
            stops.cushions(arm)[:3],
            strict=True,
        )
    )
    for j in arm.joints:
        motor = arm.motors[j.motor]
        # The gripper spec is per included angle. Each hinge moves half
        # that far, so the same horn travel takes twice the ratio.
        ratio = j.ratio * (2 if j.name == "gripper" else 1)
        continuous, peak = parts.torque_limits(arm, j)
        actuator = Actuator(
            peak=peak,
            continuous=continuous,
            speed=motor.speed / ratio,
            torque_curve=tuple(
                (rpm * math.tau / 60 / ratio, torque * ratio)
                for rpm, torque in motor.torque_curve
            ),
            stiffness=arm.arm.series_stiffness * ratio**2 if j.series else None,
            ratio=ratio,
            counts=4096 / math.tau * ratio,
            coupled=j.coupled,
            plot_load=j.motor == "gim8108",
        )
        if j.name == "gripper":
            out.append(Joint(j.name, actuator, (0.0, 100.0), gain=100 / arm.jaw_open))
        else:
            out.append(
                Joint(
                    j.name,
                    actuator,
                    travel[j.name].commands if j.name in travel else j.range,
                )
            )
    return tuple(out)


def model(
    payload: float = 0.0,
    closed: bool = False,
    device: str = "cpu",
    extra: Extra | None = None,
) -> newton.Model:
    return build(ARM, payload, closed, device, extra)


def limit_targets(goal: dict[str, float]) -> dict[str, float]:
    """Respect the crank stop and guide the hand past the base on deep folds."""
    limited = goal.copy()
    for name, cushion in zip(
        ("shoulder_pan.pos", "shoulder_lift.pos", "elbow_flex.pos"),
        CUSHIONS[:3],
        strict=True,
    ):
        lo, hi = cushion.commands
        limited[name] = max(lo, min(hi, goal[name]))
    max_fold = limited["shoulder_lift.pos"] - CUSHIONS[3].commands[0]
    limited["elbow_flex.pos"] = min(limited["elbow_flex.pos"], max_fold)
    start, end = ARM.stops.hand_guide
    fold = limited["elbow_flex.pos"]
    if fold > start:
        # Shrink permitted ranges so limiting twice (leader, then bus)
        # produces the same command as limiting once.
        free = max(0.0, (end - fold) / (end - start))
        for name in ("forearm_roll", "wrist_roll", "wrist_flex"):
            target = (
                fold - limited["shoulder_lift.pos"] - 90
                if name == "wrist_flex"
                else 0.0
            )
            lo, hi = ARM.joints[ARM.index[name]].range
            key = name + ".pos"
            limited[key] = max(
                target + free * (lo - target),
                min(target + free * (hi - target), goal[key]),
            )
    return limited


# On a bench-height pedestal, so the forearm can fold below the base, with
# the table under the hand's reach at the range centres.
PLAY = Play(
    collide=("forearm", "carrier", "hand", "jaw", "opposite"),
    floor=-0.75,
    table=(0.8, 0.0, -0.35),
)

TWIN_BASE = (0.0, -1.0, 0.0)  # level with the base, to its right


@wp.kernel
def _synchronize(
    q: wp.array[float], qd: wp.array[float], a: int, b: int, limit: float, weight: float
):
    # Project both solver results onto the common travel coordinate.
    angle = wp.lerp(q[b], q[a], weight)
    speed = wp.lerp(qd[b], qd[a], weight)
    if (angle <= 0.0 and speed < 0.0) or (angle >= limit and speed > 0.0):
        speed = 0.0
    angle = wp.clamp(angle, 0.0, limit)
    q[a] = angle
    q[b] = angle
    qd[a] = speed
    qd[b] = speed


class ArmSim(SimBus):
    """SimBus plus what the arm's drivetrain does beyond its motors.

    Kamino (PADMM or LOX) closes all four rods and reads each lug's constraint
    reaction. Featherstone takes the tree with the loop's masses
    lumped on and gets the reaction applied analytically.
    Kinematic poses the rods from the elbow and lift angles alone.
    """

    def __init__(
        self,
        robot: Robot,
        balance_mm: tuple[float, float] | None = None,
        **options: Any,
    ) -> None:
        self.arm = ARM
        options.setdefault("solver", robot.solver)
        super().__init__(robot, **options)
        self.leader_view = TwinView(
            robot, TWIN_BASE, self.play.place.floor if self.play else None, self.targets
        )
        self.workspace_view = None
        leader = self.leader_view.leader
        if leader and leader.cartesian and self.viewer:
            from robot.robots.workspace import Workspace
            from robot.robots.workspace_view import WorkspaceView

            if isinstance(leader.cartesian, Workspace):
                self.workspace_view = WorkspaceView(
                    leader.cartesian, self.model.body_label, self.overlays
                )
        self.lift_balance, self.crank_x, self.crank_z = parts.gravity_moments(
            self.arm, closed=self.closed, mounted=True
        )
        self.lift_slide, self.crank_slide = balance.slides(self.arm)
        self.auto_balance = not self.kinematic
        if balance_mm is not None:
            self.set_balance(*balance_mm)
        self._crank_torque = 0.0
        if not self.kinematic:
            m = self.model
            fingers = [self.dof["gripper"], self.dof["opposite"]]
            mask = np.zeros(m.joint_count, dtype=bool)
            mask[fingers] = True
            self.finger_mask = wp.array(mask, dtype=wp.bool, device=self.device)
            # Normally equal. A test weight at one tip adds rotational inertia
            # about its pin, so give that side its share of the momentum.
            bodies = m.joint_child.numpy()[fingers]
            inertia = (
                m.joint_armature.numpy()[fingers] + m.body_inertia.numpy()[bodies, 2, 2]
            )
            inertia += m.body_mass.numpy()[bodies] * (
                m.body_com.numpy()[bodies, :2] ** 2
            ).sum(axis=1)
            self.jaw_weight = float(inertia[0] / inertia.sum())
            self.inertia = Inertia(self.arm, self.model, closed=self.closed)
            drives = self.actuators[:3]
            self.motion = CommandMotion(np.array([a.speed for a in drives]))
            self.continuous = np.array([a.continuous for a in drives])
            self._update_at = 0.0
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

    def set_balance(self, lift_mm: float, crank_mm: float) -> None:
        """Command both nut centres in mm above the shoulder, clipped to travel."""
        self.auto_balance = False
        self.lift_slide.command(lift_mm / 1000)
        self.crank_slide.command(crank_mm / 1000)

    def step(self, dt: float | None = None) -> None:
        dt = self.dt if dt is None else dt
        super().step(dt)
        if self.kinematic:
            lift, crank = self._angles(self.state.joint_q.numpy())
            self.lift_slide.advance(dt, lift)
            self.crank_slide.advance(dt, crank)
        else:
            q, qd = self.state.joint_q, self.state.joint_qd
            wp.launch(
                _synchronize,
                dim=1,
                inputs=[
                    q,
                    qd,
                    self.dof["gripper"],
                    self.dof["opposite"],
                    self.arm.jaw_open,
                    self.jaw_weight,
                ],
                device=self.device,
            )
            # Refresh only the fingers. Preserve the solver's rods and props.
            newton.eval_fk(self.model, q, qd, self.state, joint_mask=self.finger_mask)

    def _angles(self, q: np.ndarray) -> tuple[float, float]:
        lift = float(q[self.dof["shoulder_lift"]])
        crank = (
            float(q[self.dof["elbow_flex_crank"]])
            if self.closed
            else lift - float(q[self.dof["elbow_flex"]])
        )
        return lift, crank

    def configure_overlays(self, settings: Settings) -> None:
        super().configure_overlays(settings)
        self.leader_view.configure(settings)

    def _draw_extras(self) -> None:
        from robot.robots.balance_view import draw

        q = self.state.joint_q.numpy()
        self.leader_view.frame(self.time, q)
        if self.workspace_view:
            error = self.workspace_view.frame(
                self.time, self.state.body_q.numpy(), self.leader_view.enabled
            )
            self.viewer.log_scalar("workspace/error_mm", error)
        draw(
            self.arm,
            (self.lift_slide, self.crank_slide),
            self._angles(q),
        )

    def _close_loops(self, q: np.ndarray) -> None:
        chain = {name: float(q[i]) for name, i in self.dof.items()}
        for name, angle in loop_q(self.arm, chain).items():
            q[self.dof[name]] = angle

    def send(self, goal: dict[str, float]) -> dict[str, float]:
        limited = super().send(goal)
        if not self.kinematic:
            self.motion.sample(self.time, JOINT_TO_MOTOR @ self.goal[:3])
        return limited

    def _torque_request(self, q: np.ndarray, spin: np.ndarray) -> np.ndarray:
        if self.time >= self._update_at:
            self._mass = self.inertia.matrix(self.state.body_q.numpy())
            self._damping = damping_matrix(self._mass, KP)
            self._update_at = self.time + MODEL_PERIOD

        error = JOINT_TO_MOTOR @ (self.goal[:3] - q[:3])
        feedback = KP * error - self._damping @ spin[:3]
        if self.time - self.motion.time >= STALE:
            return feedback
        # Leave peak effort available for feedback when differentiating a
        # noisy leader sample would otherwise demand a burst of torque.
        accel = self._mass @ self.motion.acceleration
        return (
            feedback
            + self._damping @ self.motion.velocity
            + np.clip(accel, -self.continuous, self.continuous)
        )

    def _motor_speeds(self, qd: np.ndarray) -> np.ndarray:
        """The elbow motor sits on the turret and turns the crank, which keeps
        parallel to the forearm: its speed is the fold less the lift."""
        speeds = super()._motor_speeds(qd).copy()
        speeds[:3] = JOINT_TO_MOTOR @ qd[:3]
        return speeds

    def _joint_forces(self, motors: np.ndarray, dt: float = 0.0) -> np.ndarray:
        """Every hinge's torque: the motors, the gravity springs, the rod drive."""
        q = self.state.joint_q.numpy()
        tau = super()._joint_forces(motors, dt)
        grip = self.dof["gripper"]
        tau[grip] = tau[self.dof["opposite"]] = motors[grip] / 2
        lift, elbow = self.dof["shoulder_lift"], self.dof["elbow_flex"]
        elevation, angle = self._angles(q)
        qd = self.state.joint_qd.numpy()
        lift_speed, crank_speed = self._angles(qd)
        if dt:
            if self.auto_balance:
                # The elbow motor drives fold minus lift, opposite crank elevation.
                self.lift_slide.trim(dt, elevation, lift_speed, float(motors[lift]))
                self.crank_slide.trim(dt, angle, crank_speed, -float(motors[elbow]))
            self.lift_slide.advance(dt, elevation)
            self.crank_slide.advance(dt, angle)
        tau[lift] += self.lift_slide.pull(elevation).torque
        on_crank = -motors[elbow] + self.crank_slide.pull(angle).torque
        pan = self.dof["shoulder_pan"]
        tau[pan] += CUSHIONS[0].torque(q[pan], qd[pan])
        tau[lift] += CUSHIONS[1].torque(elevation, lift_speed)
        fold_stop = CUSHIONS[2].torque(q[elbow], qd[elbow])
        on_crank += CUSHIONS[3].torque(angle, crank_speed)
        # The tree has no crank hinge. Apply the same penalty stop as
        # Featherstone's elbow joint, in the absolute forearm coordinate.
        penetration = math.radians(self.arm.drive.crank_min) - angle
        if not self.closed and penetration > 0:
            k = self.model.joint_limit_ke.numpy()[elbow]
            damping = self.model.joint_limit_kd.numpy()[elbow]
            on_crank += max(0.0, k * penetration - damping * (qd[lift] - qd[elbow]))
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
        tau[elbow] += fold_stop
        return tau

    def rod_torque(self) -> float:
        """N·m the rods put on the elbow: a closed model's summed reactions,
        or the crank torque the tree applies in their place."""
        if not self.closed:
            return self._crank_torque
        lambdas = self.state.joint_lambdas.numpy()
        loads = (-float(axis @ lambdas[rows]) for rows, axis in self.lugs)
        return sum(f * a for f, a in zip(loads, self.levers()))

    def split(self, torque: float) -> tuple[float, ...]:
        """Each rod's force in N, tension positive, carrying `torque` together.

        Four rigid rods on one hinge are redundant, so a solver's own split of
        their reactions is arbitrary and wanders by hundreds of newtons as the
        arm moves. Equal rods share a load in proportion to their lever arms,
        the minimum-norm split, so that is what the plots show.
        """
        levers = self.levers()
        denom = sum(a * a for a in levers)
        return tuple(torque * a / denom for a in levers)

    @property
    def rod_forces(self) -> tuple[float, ...]:
        return self.split(self.rod_torque())

    def levers(self) -> tuple[float, ...]:
        q = self.state.joint_q.numpy()
        return self.arm.drive.arms(float(q[self.dof["elbow_flex"]]))

    def scalars(self) -> dict[str, float]:
        lift, crank = self._angles(self.state.joint_q.numpy())
        values = {}
        for name, slide, angle, ideal in (
            ("lift", self.lift_slide, lift, self.lift_balance * math.cos(lift)),
            (
                "crank",
                self.crank_slide,
                crank,
                self.crank_x * math.cos(crank) - self.crank_z * math.sin(crank),
            ),
        ):
            pull = slide.pull(angle)
            values[f"height_mm/{name}"] = slide.height * 1000
            values[f"stepper_rpm/{name}"] = slide.rpm
            values[f"stepper_limited/{name}"] = float(slide.limited)
            values[f"stepper_Nm/{name}"] = slide.shaft_torque(pull)
            values[f"spring_mm/{name}"] = pull.length * 1000
            values[f"tension_N/{name}"] = pull.tension
            values[f"thrust_N/{name}"] = pull.thrust
            values[f"raise_Nm/{name}"] = pull.screw_torque
            values[f"mast_Nm/{name}"] = slide.mast_moment(pull)
            values[f"balance_Nm/{name}"] = pull.torque
            values[f"ideal_Nm/{name}"] = ideal
            values[f"residual_Nm/{name}"] = ideal - pull.torque
        if self.kinematic:
            return values
        torque = self.rod_torque()
        loads = self.split(torque)
        values.update(
            {f"rod/{name}/force": f for name, f in zip(("A-", "A+", "B-", "B+"), loads)}
        )
        values["rod/torque"] = torque
        return values


ROBOT = Robot(
    "arm",
    joints(ARM),
    model,
    fingertips=Fingertips(
        tip="jaw",
        tip_at=ARM.claw_tip,
        other_tip=("opposite", (ARM.claw_tip[0], ARM.claw.offset, 0.0)),
    ),
    sim=ArmSim,
    solver="lox",
    play=PLAY,
    limit_targets=limit_targets,
)
