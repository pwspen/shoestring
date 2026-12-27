"""The next arm (robot.arm, hardware/arm.md) as a robot: its joints and
actuators from arm.toml, its Newton model, and the simulator additions no other
robot has, including the balance springs and coupled shoulder and elbow capstans.
No live driver yet; its motors' CAN and serial buses aren't built.
"""

# Newton types its arrays Optional and Kamino's layout is private; the calls
# here follow its examples.
# pyright: reportOptionalMemberAccess=false, reportAttributeAccessIssue=false

import math
from collections import deque
from functools import cache, lru_cache
from typing import Any

import newton
import numpy as np

from robot.arm import (
    balance,
    bowden,
    capstan,
    contributions,
    fingers,
    grasp,
    metrics,
    parts,
    spec,
    stops,
    tripod,
    wide_wrist,
    zones,
)
from robot.arm.model import build, loop_q
from robot.arm.paddle import installed
from robot.arm.split import passive, shaft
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

ARM = spec.active()
CUSHIONS = stops.cushions(ARM)


@cache
def _benchmark_parts():
    return contributions.breakdown(metrics.Assembly(ARM))


WRIST = ("wrist_flex", "wrist_deviation")
HAND_RADII = np.array(ARM.bank.pitches[1::2])[tripod.FINGER_ORDER] / 2
HAND = None if ARM.integrated else grasp.Drive(ARM)
PORTS = installed.AXES if ARM.integrated else grasp.PORTS
HAND_AXES = installed.AXES if ARM.integrated else grasp.AXES
SPANS = shaft.Spans(ARM) if ARM.split.enabled else None


@lru_cache(maxsize=4096)
def _wrist_map(pitch_deg: int, side_deg: int) -> np.ndarray:
    """Servo radians per joint radian, sampled on a one-degree grid."""
    pose = tripod.project(ARM.tripod, math.radians(pitch_deg), math.radians(side_deg))
    radii = np.array(ARM.bank.pitches[::2]) / 2
    return wide_wrist.route(ARM, *pose).jac / radii[:, None]


def wrist_map(pitch: float, side: float) -> np.ndarray:
    return _wrist_map(round(math.degrees(pitch)), round(math.degrees(side)))


def trim_rates(goal: dict[str, float]) -> dict[str, float]:
    """No-load degrees/s at the current command, including spring take-up."""
    speed = ARM.motors["sts3215"].speed
    pitch, side = (math.radians(goal[name + ".pos"]) for name in WRIST)
    rates = {
        name: math.degrees(ROBOT.joints[ROBOT.index[name]].actuator.speed)
        for name in ("shoulder_pan", "shoulder_lift", "elbow_flex", "forearm_roll")
    }
    if ARM.integrated:
        rates["forearm_roll"] = 0.0
    ratios = np.max(abs(wrist_map(pitch, side)), axis=0)
    for name, ratio in zip(WRIST, ratios, strict=True):
        rates[name] = math.degrees(speed / ratio)
    if ARM.integrated:
        for name in PORTS:
            rates[name] = math.degrees(ROBOT.joints[ROBOT.index[name]].actuator.speed)
        return rates
    q = np.radians([goal[name + ".pos"] for name in grasp.PORTS])
    compliance = tripod.compliance(ARM)
    # Differentiate the same drum command the hand servos follow.
    for name, delta in zip(grasp.PORTS, np.eye(3) * 1e-5, strict=True):
        travel = HAND.command(*(q + delta), compliance) - HAND.command(
            *(q - delta), compliance
        )
        ratio = max(abs(travel / HAND_RADII)) / 2e-5
        rates[name] = math.degrees(speed / ratio)
    return rates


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
        stiffness = arm.arm.series_stiffness * ratio**2 if j.series else None
        if arm.split.enabled and j.name == "forearm_roll":
            stiffness = shaft.series(arm)
        actuator = Actuator(
            peak=peak,
            continuous=continuous,
            speed=motor.speed / ratio,
            torque_curve=tuple(
                (rpm * math.tau / 60 / ratio, torque * ratio)
                for rpm, torque in motor.torque_curve
            ),
            stiffness=stiffness,
            ratio=ratio,
            counts=4096 / math.tau * ratio,
            coupled=j.coupled,
            plot_load=j.motor == "gim8108",
        )
        out.append(
            Joint(
                j.name,
                actuator,
                (0, 0)
                if arm.integrated and j.name == "forearm_roll"
                else travel[j.name].commands
                if j.name in travel
                else j.range,
            )
        )
    servo = arm.motors["sts3215"]
    # Nominal single-axis speeds. Physics resolves shared lines at each pose.
    neutral = wide_wrist.route(arm, 0, 0).jac / (
        np.array(arm.bank.pitches[::2])[:, None] / 2
    )
    for name, limit, ratio in zip(
        WRIST, arm.tripod.axis_limits, np.max(abs(neutral), axis=0), strict=True
    ):
        drive = Actuator(
            servo.peak,
            servo.continuous,
            servo.speed / ratio,
            stiffness=arm.arm.series_stiffness,
            plot_load=False,
        )
        out.append(Joint(name, drive, (-limit, limit)))
    if arm.integrated:
        # Equivalent position drives only. The return and inlet are uncalibrated.
        for port, name in enumerate(installed.AXES):
            radius = arm.bank.pitches[2 * tripod.FINGER_ORDER[port] + 1] / 2
            ratio = arm.ribbed.pitch / radius
            drive = Actuator(
                servo.peak * ratio,
                servo.continuous * ratio,
                servo.speed / ratio,
                stiffness=arm.arm.series_stiffness,
                plot_load=False,
            )
            out.append(Joint(name, drive, installed.limits(arm)))
        return tuple(out)
    for name in grasp.AXES[:3]:
        port = grasp.PORTS.index(name)
        radius = arm.bank.pitches[2 * tripod.FINGER_ORDER[port] + 1] / 2
        actuator = Actuator(
            servo.peak,
            servo.continuous,
            servo.speed,
            stiffness=radius**2 / tripod.compliance(arm),
            plot_load=False,
        )
        bounds = (0, arm.fingers.splay) if name == "splay" else arm.fingers.curl_range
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
    """Apply the arm-specific guide and absolute forearm stop."""
    return trim_targets(goal)[1]


def trim_targets(goal: dict[str, float]) -> tuple[dict[str, float], dict[str, float]]:
    """Return the bounded command and the pose after the deep-fold guide."""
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
    fold = min(
        limited["elbow_flex.pos"],
        limited["shoulder_lift.pos"] - CUSHIONS[3].commands[0],
    )
    command = limited
    if ARM.split.enabled:
        from robot.arm.split.layout import guide

        fold, weight = guide(ARM, limited["shoulder_lift.pos"], fold)
        limited["elbow_flex.pos"] = fold
        if weight:
            # Keep the input to the blend so a continuing sweep applies it once.
            limited = command.copy()
            pinch = installed.limits(ARM)[0] if ARM.integrated else 0.0
            for key, target in (
                ("forearm_roll", 0),
                ("wrist_deviation", 0),
                ("wrist_flex", ARM.split.pitch),
                *(
                    (name, pinch)
                    for name in (installed.AXES if ARM.integrated else grasp.PORTS)
                ),
            ):
                name = key + ".pos"
                limited[name] = target + (1 - weight) * (limited.get(name, 0) - target)
    else:
        limited["elbow_flex.pos"] = min(fold, ARM.stops.hand_guide[0])
    if not ARM.integrated and limited.get("splay.pos", 0) < ARM.fingers.splay:
        for key in ("thumb.pos", "pair.pos"):
            if limited.get(key, 0) < 0:
                command[key] = limited[key] = 0
    return command, limited


# On a bench-height pedestal, so the forearm can fold below the base, with
# the table under the hand's reach at the range centres.
PLAY = Play(
    collide=(
        "forearm",
        "carrier",
        "hand",
        *(installed.AXES if ARM.integrated else fingers.BODIES),
    ),
    floor=-0.75,
    table=(0.62, 0.0, -0.25) if ARM.split.enabled else (0.8, 0.0, -0.35),
)

TWIN_BASE = (0.0, -0.25, 0.0)  # level with the base, to its right


class ArmSim(SimBus):
    """SimBus plus what the arm's drivetrain does beyond its motors.

    Both backends use an ideal taut cable with the same velocity and
    virtual-work maps. Strand telemetry estimates load before slip.
    """

    def __init__(
        self,
        robot: Robot,
        balance_mm: tuple[float, float] | None = None,
        twin_base: tuple[float, float, float] = TWIN_BASE,
        twin_pan_limit: float = math.inf,
        **options: Any,
    ) -> None:
        self.arm = ARM
        self.zone_legend = None
        self._zone_selection = ("materials", "Extended")
        options.setdefault("solver", robot.solver)
        if ARM.split.enabled and options.get("targets") is None:

            def folding(t):
                out = {j.name + ".pos": 0.0 for j in robot.joints}
                lo, hi = ARM.split.command
                out["shoulder_lift.pos"] = ARM.split.lift
                out["elbow_flex.pos"] = lo + (hi - lo) * (1 - math.cos(t * 0.25)) / 2
                if ARM.integrated:
                    lo, hi = installed.limits(ARM)
                    opening = lo + (hi - lo) * (1 + math.cos(t * math.tau / 5)) / 2
                    out.update({name + ".pos": opening for name in PORTS})
                return out

            options["targets"] = folding
        super().__init__(robot, **options)
        if self.viewer:
            from robot.robots.cable_view import CableView

            self.viewer.add_overlay(CableView(self.arm, self.dof).draw)
            if not ARM.integrated:
                _benchmark_parts()  # Compute before the first control cycle.
        self.leader_view = TwinView(
            robot,
            twin_base,
            self.play.place.floor if self.play else None,
            self.targets,
            pan_limit=twin_pan_limit,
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
        self.drive = HAND
        self.wrist = [self.dof[name] for name in WRIST]
        self.hand_axes = [self.dof[k] for k in HAND_AXES]
        self.ports = [self.dof[k] for k in PORTS]
        self.radii = HAND_RADII
        self.roll_axis = self.dof["forearm_roll"]
        self.bank_axis = self.dof.get("bank_roll")
        self.bank_history = deque(maxlen=1 + round(ARM.split.bank_delay / self.dt))
        self.wrist_payout = np.zeros(3)
        self.wrist_tensions = np.full(3, ARM.tripod.pretension, dtype=float)
        self.inward = False
        self.drum = None if ARM.integrated else self._drum_command()
        self.pulls = np.zeros(3)
        self.inertia = Inertia(self.arm, self.model, closed=self.closed)
        self.lift_slide, self.crank_slide = balance.slides(self.arm)
        self.crank_slide.engaged = self.arm.split.enabled and not ARM.integrated
        self.auto_balance = not (self.kinematic or self.arm.split.enabled)
        if balance_mm is not None:
            self.set_balance(*balance_mm)
        self.capstan_effort = np.zeros(2)
        if not self.kinematic:
            drives = self.actuators[:3]
            self.motion = CommandMotion(np.array([a.speed for a in drives]))
            self.continuous = np.array([a.continuous for a in drives])
            self._update_at = 0.0

    def set_balance(self, lift_mm: float, crank_mm: float) -> None:
        """Clip to installed travel, which is zero for fixed posts."""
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
        crank = lift - float(q[self.dof["elbow_flex"]])
        return lift, crank

    def configure_overlays(self, settings: Settings) -> None:
        super().configure_overlays(settings)
        self.leader_view.configure(settings)
        metric = settings.zone_metric or "materials"
        selection = (metric, settings.zone_pose)
        if self.viewer and not ARM.integrated and selection != self._zone_selection:
            scale = (
                None
                if metric == "materials"
                else zones.scale(_benchmark_parts(), *selection)
            )
            self.viewer.recolor(scale.colors if scale else {})
            self.zone_legend = scale.legend if scale else None
            self._zone_selection = selection

    def _draw_extras(self) -> None:
        q = self.state.joint_q.numpy()
        self.leader_view.frame(self.time, q)
        if self.workspace_view:
            error = self.workspace_view.frame(
                self.time, self.state.body_q.numpy(), self.leader_view.enabled
            )
            self.viewer.log_scalar("workspace/error_mm", error)
        self.draw_balance(q)

    def draw_balance(self, q: np.ndarray) -> None:
        from robot.robots.balance_view import draw

        draw(
            self.arm,
            (self.lift_slide, self.crank_slide),
            self._angles(q),
        )

    def _close_loops(self, q: np.ndarray) -> None:
        if ARM.integrated:
            q[self.roll_axis] = 0
        if self.bank_axis is not None:
            # Kinematic viewer only, ideal following without friction or lag.
            q[self.bank_axis] = q[self.roll_axis]
        if not ARM.integrated:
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
        lift, fore = self._angles(q)
        request = self._hold + KP * error - self._damping @ spin[:3]
        fore_assist = self.crank_slide.pull(fore).torque
        request[1] -= self.lift_slide.pull(lift).torque + 0.5 * fore_assist
        request[2] += fore_assist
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

    def _drum_command(self, hand=None):
        """Sequence actual hinges even when a fast squeeze skips trigger stages."""
        thumb, pair, splay = self.goal[self.ports]
        f = self.arm.fingers
        if hand is not None:
            if min(thumb, pair) < 0:
                if min(hand[1], hand[3]) < math.radians(f.curl_splay):
                    thumb, pair = max(0, thumb), max(0, pair)
                else:
                    self.inward = True
            elif self.inward:
                # Keep the pair apart until the caps have uncrossed.
                if (
                    min(hand[0], hand[2], hand[4]) >= 0
                    and max(hand[5:]) <= self.drive.bend
                ):
                    self.inward = False
                elif splay < self.drive.spread:
                    opening = math.radians(f.release_open)
                    thumb, pair = max(opening, thumb), max(opening, pair)
                    splay = self.drive.spread
        return self.drive.command(thumb, pair, splay, tripod.compliance(self.arm))

    def relative_roll(self, q):
        return float(q[self.roll_axis]) - (
            0 if self.bank_axis is None else float(q[self.bank_axis])
        )

    def _motors(self, dt, state=None):
        """Hand servos wind cable against the idler. A slack line cannot push."""
        state = state or self._joint_state()
        # Preserve direction while limiting the fastest of the three lines.
        delta = self.goal[self.wrist] - self.horn[self.wrist]
        winding = wrist_map(*state[0][self.wrist]) @ delta
        step = self.arm.motors["sts3215"].speed * dt
        preload = None
        payout = commanded = 0.0
        if SPANS is not None:
            i = self.roll_axis
            extra, _ = SPANS.at(self.relative_roll(state[0]))
            self.bank_history.append(
                0 if self.bank_axis is None else float(state[0][self.bank_axis])
            )
            sensed, sensed_lever = SPANS.at(state[0][i] - self.bank_history[0])
            commanded = sensed[3:]
            # Pay out the measured span first, respecting each winder's speed.
            radii = np.array(ARM.bank.pitches[::2]) / 2
            advance = np.clip(
                sensed[:3] - self.wrist_payout, -step * radii, step * radii
            )
            self.wrist_payout += advance
            self.wrist_tensions = np.maximum(
                0,
                ARM.tripod.pretension
                + (extra[:3] - self.wrist_payout) / tripod.compliance(ARM),
            )
            payout = extra[3:]
            step = np.maximum(0, step - abs(advance / radii))
            preload = {
                i: float(
                    sensed_lever[:3].sum() * ARM.tripod.pretension
                    + sensed_lever[3:] @ self.pulls
                )
            }
        delta *= min(1.0, min(step / np.maximum(abs(winding), 1e-15)))
        limits = dict(zip(self.wrist, abs(delta), strict=True))
        if ARM.integrated:
            return self._direct_motors(dt, state, len(self.goal), limits, preload)
        motors = self._direct_motors(dt, state, min(self.ports), limits, preload)
        hand = state[0][self.hand_axes]
        travel = self.drive.travel(hand) - payout
        servo = self.arm.motors["sts3215"]
        step = servo.speed * self.radii * dt
        self.drum += np.clip(
            self._drum_command(hand) - commanded - self.drum, -step, step
        )
        self.pulls = np.clip(
            (self.drum - travel) / tripod.compliance(ARM),
            0,
            servo.continuous / self.radii,
        )
        self.drum = np.minimum(self.drum, travel + self.pulls * tripod.compliance(ARM))
        self.horn[self.ports] = self.drum / self.radii
        motors[self.ports] = self.pulls * self.radii
        self.deflection[self.ports] = self.pulls * tripod.compliance(ARM) / self.radii
        return motors

    def _motor_speeds(self, qd: np.ndarray) -> np.ndarray:
        """Output-referred speeds, including upper-arm rotation."""
        speeds = super()._motor_speeds(qd).copy()
        speeds[:3] = JOINT_TO_MOTOR @ qd[:3]
        return speeds

    def _joint_forces(
        self,
        motors: np.ndarray,
        dt: float = 0.0,
        state: tuple[np.ndarray, np.ndarray] | None = None,
    ) -> np.ndarray:
        """Every hinge's torque: the motors, the gravity springs, the capstan drives."""
        q, qd = state or self._joint_state()
        tau = super()._joint_forces(motors, dt, state)
        if SPANS is not None:
            # Virtual work. The servo has to supply this load even when
            # perfect payout keeps the grip unchanged.
            _, lever = SPANS.at(self.relative_roll(q))
            reaction = lever[:3] @ self.wrist_tensions
            if not ARM.integrated:
                reaction += lever[3:] @ (motors[self.ports] / self.radii)
            tau[self.roll_axis] -= reaction
            j = self.bank_axis
            if j is not None:
                tau[j] += reaction - passive.drag(self.arm, q[j], qd[j])
        if not ARM.integrated:
            tau[self.hand_axes] = self.drive.forces(
                q[self.hand_axes], qd[self.hand_axes], motors[self.ports] / self.radii
            )
        lift, elbow = self.dof["shoulder_lift"], self.dof["elbow_flex"]
        elevation, angle = self._angles(q)
        lift_speed, crank_speed = self._angles(qd)
        if dt:
            if self.auto_balance:
                self.lift_slide.trim(dt, elevation, lift_speed, float(motors[lift]))
            self.lift_slide.advance(dt, elevation)
            self.crank_slide.advance(dt, angle)
        tau[lift] += self.lift_slide.pull(elevation).torque
        self.capstan_effort[:] = motors[[lift, elbow]]
        tau[lift] += JOINT_TO_MOTOR[2, 1] * motors[elbow]
        on_crank = self.crank_slide.pull(angle).torque
        pan = self.dof["shoulder_pan"]
        tau[pan] += CUSHIONS[0].torque(q[pan], qd[pan])
        tau[lift] += CUSHIONS[1].torque(elevation, lift_speed)
        fold_stop = CUSHIONS[2].torque(q[elbow], qd[elbow])
        on_crank += CUSHIONS[3].torque(angle, crank_speed)
        # The tree has no crank hinge. Apply the same penalty stop as
        # Featherstone's elbow joint, in the absolute forearm coordinate.
        penetration = math.radians(self.arm.drive.crank_min) - angle
        if penetration > 0:
            k = self.model.joint_limit_ke.numpy()[elbow]
            damping = self.model.joint_limit_kd.numpy()[elbow]
            on_crank += max(0.0, k * penetration - damping * (qd[lift] - qd[elbow]))
        tau[lift] += on_crank
        tau[elbow] += fold_stop - on_crank
        return tau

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
        openings = [travel_angle(name) for name in PORTS]
        if ARM.integrated:
            openings.append(0.0)  # Unused splay port.
        line, forces = tripod.pulls(self.arm, pitch, side, openings)
        if not ARM.integrated:
            travel = self.drive.travel(q[self.hand_axes])
            line[1::2] = travel[tripod.FINGER_ORDER]
        if SPANS is not None:
            extra, _ = SPANS.at(self.relative_roll(q))
            line[::2] -= extra[:3]
            if not ARM.integrated:
                line[1::2] -= extra[3:][tripod.FINGER_ORDER]
        values = {
            f"takeup_mm/{name}": float(v * 1000)
            for name, v in zip(tripod.CHANNELS, line, strict=True)
        } | {
            f"unloaded_N/{name}": float(v)
            for name, v in zip(tripod.CHANNELS[::2], forces, strict=True)
        }
        # Spool estimate relative to the open, neutral hand at nominal
        # pretension with assumed compliance. No measured sensor feedback.
        drum = line.copy()
        drum[::2] += tripod.compliance(ARM) * (forces - t.pretension)
        if ARM.integrated:
            # The paddle inlet and return loads are unknown.
            for name, value in zip(tripod.CHANNELS[::2], drum[::2], strict=True):
                values[f"drum_mm/{name}"] = float(value * 1000)
            return values
        housing = bowden.loop(self.arm, pitch, side, jointed=True)
        radii = housing.bends
        closing = self.drive.bias(travel) * np.exp(t.friction * housing.wrap)
        drum[1::2] += (
            tripod.compliance(ARM)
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
            for name in ("wrist_flex", "wrist_deviation", *HAND_AXES[:3])
        }
        if self.bank_axis is not None:
            values["encoder_deg/bank_roll"] = math.degrees(q[self.bank_axis])
            values["pose_deg/relative_roll"] = math.degrees(self.relative_roll(q))
        for key in HAND_AXES[3:]:
            values["pose_deg/" + key] = math.degrees(float(q[self.dof[key]]))
        if not self.kinematic and not ARM.integrated:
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
            if slide.direct:
                values["per_spring_N/lift"] = pull.tension / slide.spring.count
            elif slide.fixed:
                values[f"return_N/{name}"] = pull.return_load
            else:
                values[f"mast_Nm/{name}"] = slide.mast_moment(pull)
            values[f"balance_Nm/{name}"] = pull.torque
            values[f"ideal_Nm/{name}"] = ideal
            values[f"residual_Nm/{name}"] = ideal - pull.torque
        values["residual_Nm/lift"] -= 0.5 * values["balance_Nm/crank"]
        if self.kinematic:
            return values
        if ARM.integrated:
            # Preload and friction have not been established for the printed drive.
            effort = float(self.capstan_effort[1])
            values["capstan/elbow/Nm"] = effort
            values["capstan/elbow/delta_N"] = effort / (
                2 * self.arm.trio.pitch_radius / 1000
            )
            return values
        for name, effort in zip(("lift", "elbow"), self.capstan_effort, strict=True):
            a, b = capstan.tensions(self.arm.capstan, float(effort))
            values[f"capstan/{name}/A_N"] = a
            values[f"capstan/{name}/B_N"] = b
            values[f"capstan/{name}/Nm"] = float(effort)
        return values


ROBOT = Robot(
    "arm",
    joints(ARM),
    model,
    fingertips=Fingertips(
        "thumb",
        installed.tip(ARM),
        tuple(("pair", installed.tip(ARM, lane)) for lane in (1, -1)),
    )
    if ARM.integrated
    else Fingertips(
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
