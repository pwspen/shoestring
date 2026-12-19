"""The next arm (robot.arm, hardware/arm.md) as a robot: its joints and
actuators from arm.toml, its Newton model, and the simulator additions no other
robot has: the two gravity-balance springs and the elbow's rod parallelogram.
No live driver yet; its motors' CAN and serial buses aren't built.
"""

# Newton types its arrays Optional and Kamino's layout is private; the calls
# here follow its examples.
# pyright: reportOptionalMemberAccess=false, reportAttributeAccessIssue=false

import math
from functools import cache
from typing import Any

import newton
import numpy as np

from robot.arm import (
    balance,
    bowden,
    contributions,
    fingers,
    grasp,
    metrics,
    parts,
    spec,
    stops,
    tripod,
    zones,
)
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


@cache
def _benchmark_parts():
    return contributions.breakdown(metrics.Assembly(ARM))


def joints(arm: spec.Arm) -> tuple[Joint, ...]:
    """The spec's joints in dashboard units: degrees."""
    out = []
    travel = dict(
        zip(
            ("shoulder_pan", "shoulder_lift", "elbow_flex"),
            stops.cushions(arm)[:3],
            strict=True,
        )
    )
    for j in arm.joints[: arm.index["wrist_flex"]]:
        motor = arm.motors[j.motor]
        ratio = j.ratio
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
        out.append(
            Joint(
                j.name,
                actuator,
                travel[j.name].commands if j.name in travel else j.range,
            )
        )
    # Approximate each distal axis with a direct series-elastic servo.
    servo = arm.motors["sts3215"]
    drive = Actuator(
        servo.peak,
        servo.continuous,
        servo.speed,
        stiffness=arm.arm.series_stiffness,
        plot_load=False,
    )
    for name, limit in zip(
        ("wrist_flex", "wrist_deviation"), arm.tripod.axis_limits, strict=True
    ):
        out.append(Joint(name, drive, (-limit, limit)))
    for name in grasp.AXES[:3]:
        port = grasp.PORTS.index(name)
        radius = arm.bank.pitches[2 * tripod.FINGER_ORDER[port] + 1] / 2
        actuator = Actuator(
            servo.peak,
            servo.continuous,
            servo.speed,
            stiffness=radius**2 / tripod.compliance(),
            plot_load=False,
        )
        bounds = (0, arm.fingers.splay) if name == "splay" else arm.tripod.finger_range
        out.append(Joint(name, actuator, bounds))
    return tuple(out)


def model(
    payload: float = 0.0,
    closed: bool = False,
    device: str = "cpu",
    extra: Extra | None = None,
) -> newton.Model:
    return build(ARM, payload, closed, device, extra)


def limit_targets(goal: dict[str, float]) -> dict[str, float]:
    """Stop before the old claw's deep-fold guide and respect the crank stop."""
    limited = goal.copy()
    for joint in ROBOT.joints:
        key = joint.name + ".pos"
        if key in goal:
            lo, hi = joint.range
            limited[key] = max(lo, min(hi, goal[key]))
    keys = ("wrist_flex.pos", "wrist_deviation.pos")
    if all(k in limited for k in keys):
        angles = tuple(math.radians(limited[k]) for k in keys)
        clipped = tripod.project(ARM.tripod, *angles)
        if angles != clipped:
            limited.update(zip(keys, map(math.degrees, clipped), strict=True))
    limited["elbow_flex.pos"] = min(
        limited["elbow_flex.pos"],
        ARM.stops.hand_guide[0],
        limited["shoulder_lift.pos"] - CUSHIONS[3].commands[0],
    )
    return limited


# On a bench-height pedestal, so the forearm can fold below the base, with
# the table under the hand's reach at the range centres.
PLAY = Play(
    collide=("forearm", "carrier", "hand", *fingers.BODIES),
    floor=-0.75,
    table=(0.8, 0.0, -0.35),
)

TWIN_BASE = (0.0, -1.0, 0.0)  # level with the base, to its right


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
        self.zone_legend = None
        self._zone_selection = ("materials", "Extended")
        options.setdefault("solver", robot.solver)
        super().__init__(robot, **options)
        if self.viewer:
            from robot.robots.cable_view import CableView

            self.viewer.add_overlay(CableView(self.arm, self.dof).draw)
            _benchmark_parts()  # Compute before the first control cycle.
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
        self.drive = grasp.Drive(ARM)
        self.hand_axes = [self.dof[k] for k in grasp.AXES]
        self.ports = [self.dof[k] for k in grasp.PORTS]
        self.radii = np.array(ARM.bank.pitches[1::2])[tripod.FINGER_ORDER] / 2
        self.drum = self._drum_command()
        self.pulls = np.zeros(3)
        self.inertia = Inertia(self.arm, self.model, closed=self.closed)
        self.lift_slide, self.crank_slide = balance.slides(self.arm)
        self.auto_balance = not self.kinematic
        if balance_mm is not None:
            self.set_balance(*balance_mm)
        self._crank_torque = 0.0
        if not self.kinematic:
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
        metric = settings.zone_metric or "materials"
        selection = (metric, settings.zone_pose)
        if self.viewer and selection != self._zone_selection:
            scale = (
                None
                if metric == "materials"
                else zones.scale(_benchmark_parts(), *selection)
            )
            self.viewer.recolor(scale.colors if scale else {})
            self.zone_legend = scale.legend if scale else None
            self._zone_selection = selection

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
        q[self.hand_axes] = self.drive.pose(*q[self.ports])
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
            self._mass, self._hold = self.inertia.dynamics(self.state.body_q.numpy())
            self._damping = damping_matrix(self._mass, KP)
            self._update_at = self.time + MODEL_PERIOD

        error = JOINT_TO_MOTOR @ (self.goal[:3] - q[:3])
        # The crank motor drives negative elevation. Use measured guide heights,
        # including while the trim drive is moving or stalled.
        lift, crank = self._angles(q)
        request = self._hold + KP * error - self._damping @ spin[:3]
        request[1] -= self.lift_slide.pull(lift).torque
        request[2] += self.crank_slide.pull(crank).torque
        if self.time - self.motion.time >= STALE:
            return request
        # Leave peak effort available for feedback when differentiating a
        # noisy leader sample would otherwise demand a burst of torque.
        accel = self._mass @ self.motion.acceleration
        return (
            request
            + self._damping @ self.motion.velocity
            + np.clip(accel, -self.continuous, self.continuous)
        )

    def _drum_command(self):
        return self.drive.command(*self.goal[self.ports], tripod.compliance())

    def _motors(self, dt, state=None):
        """Hand servos wind cable against the idler. A slack line cannot push."""
        state = state or self._joint_state()
        motors = self._direct_motors(dt, state, min(self.ports))
        travel = self.drive.travel(state[0][self.hand_axes])
        servo = self.arm.motors["sts3215"]
        step = servo.speed * self.radii * dt
        self.drum += np.clip(self._drum_command() - self.drum, -step, step)
        self.pulls = np.clip(
            (self.drum - travel) / tripod.compliance(), 0, servo.continuous / self.radii
        )
        self.drum = np.minimum(self.drum, travel + self.pulls * tripod.compliance())
        self.horn[self.ports] = self.drum / self.radii
        motors[self.ports] = self.pulls * self.radii
        self.deflection[self.ports] = self.pulls * tripod.compliance() / self.radii
        return motors

    def _motor_speeds(self, qd: np.ndarray) -> np.ndarray:
        """The elbow motor sits on the turret and turns the crank, which keeps
        parallel to the forearm: its speed is the fold less the lift."""
        speeds = super()._motor_speeds(qd).copy()
        speeds[:3] = JOINT_TO_MOTOR @ qd[:3]
        return speeds

    def _joint_forces(
        self,
        motors: np.ndarray,
        dt: float = 0.0,
        state: tuple[np.ndarray, np.ndarray] | None = None,
    ) -> np.ndarray:
        """Every hinge's torque: the motors, the gravity springs, the rod drive."""
        q, qd = state or self._joint_state()
        tau = super()._joint_forces(motors, dt, state)
        tau[self.hand_axes] = self.drive.forces(
            q[self.hand_axes], qd[self.hand_axes], motors[self.ports] / self.radii
        )
        lift, elbow = self.dof["shoulder_lift"], self.dof["elbow_flex"]
        elevation, angle = self._angles(q)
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

    def tendon_estimates(self) -> dict[str, float]:
        """On-demand cable routing and unloaded tensions, outside the live loop."""
        q = self.state.joint_q.numpy()

        # Solver limits can overshoot slightly. Estimate take-up within travel.
        def travel_angle(name: str) -> float:
            lo, hi = ROBOT.joints[ROBOT.index[name]].range
            return min(
                math.radians(hi), max(math.radians(lo), float(q[self.dof[name]]))
            )

        t = self.arm.tripod
        pitch, side = tripod.project(
            t, travel_angle("wrist_flex"), travel_angle("wrist_deviation")
        )
        housing = bowden.loop(self.arm, pitch, side, jointed=True)
        radii = housing.bends
        line, forces = tripod.pulls(
            self.arm,
            pitch,
            side,
            [travel_angle(name) for name in grasp.PORTS],
        )
        travel = self.drive.travel(q[self.hand_axes])
        line[1::2] = travel[tripod.FINGER_ORDER]
        values = {
            f"takeup_mm/{name}": float(v * 1000)
            for name, v in zip(tripod.CHANNELS, line, strict=True)
        } | {
            f"unloaded_N/{name}": float(v)
            for name, v in zip(tripod.CHANNELS[::2], forces, strict=True)
        }
        closing = self.drive.bias(travel) * np.exp(t.friction * housing.wrap)
        # Spool estimate relative to the open, neutral hand at nominal
        # pretension, including idler travel. No payload or cord stretch.
        drum = line.copy()
        drum[::2] += tripod.compliance() * (forces - t.pretension)
        drum[1::2] += (
            tripod.compliance()
            * ((closing - self.drive.bias(np.zeros(3)))[tripod.FINGER_ORDER])
        )
        for name, value in zip(tripod.CHANNELS, drum, strict=True):
            values[f"drum_mm/{name}"] = float(value * 1000)
        for name, radius, pull in zip(grasp.PORTS, radii, closing, strict=True):
            values[f"bend_mm/{name}"] = float(radius * 1000)
            values[f"closing_upstream_N/{name}"] = float(pull)
        return values

    def scalars(self) -> dict[str, float]:
        q = self.state.joint_q.numpy()
        lift, crank = self._angles(q)
        values = {
            f"encoder_deg/{name}": math.degrees(float(q[self.dof[name]]))
            for name in ("wrist_flex", "wrist_deviation", *grasp.AXES[:3])
        }
        for key in grasp.AXES[3:]:
            values["pose_deg/" + key] = math.degrees(float(q[self.dof[key]]))
        if not self.kinematic:
            for key, pull in zip(grasp.PORTS, self.pulls, strict=True):
                values["line_N/" + key] = float(pull)
        _, hold = self.inertia.dynamics(self.state.body_q.numpy())
        for name, slide, angle, ideal in (
            ("lift", self.lift_slide, lift, hold[1]),
            ("crank", self.crank_slide, crank, -hold[2]),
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
        tip="thumb",
        tip_at=grasp.tip(ARM.fingers),
        other_tips=tuple(
            (name, grasp.tip(ARM.fingers, -1, lane))
            for name, lane in zip(tripod.DIGITS[1:], (1, -1), strict=True)
        ),
    ),
    grip_joints=grasp.PORTS[:2],
    sim=ArmSim,
    solver="lox",
    play=PLAY,
    limit_targets=limit_targets,
)
