"""A robot's Newton model behind the bus interface the control loop and
dashboard speak, so `sim` runs the same loop and page as the hardware.

On top of the rigid bodies, in plain Python per step: torque motors with their
driver's position loop clipped by the torque–speed curve, falling to none at
no-load speed while driving, servos whose horns move at servo
speed through their stiffness (and are back-driven when they stall), and
tendons that also wrap another joint's axis. A robot adds forces of its own
(springs, rod drives) in a SimBus subclass, see robots/arm.py. A Newton viewer,
if given, gets the bodies and each joint's torque and deflection every frame.

Solvers: `featherstone` steps a tree; `kamino` keeps closed loops and solves
them with Kamino's PADMM backend, exact but far slower than real time; `lox`
is Kamino's LOX backend at 2 ms steps; and
`kinematic` skips the dynamics and poses the joints at their goals.

With a playground (robot.play), its props are built into the model and
collide with each other and the robot's solid parts; its games are scored
every read and drawn in the frame.
"""

# Newton types its arrays Optional/float32 and `contacts` non-Optional; the
# calls here follow its examples. warp's config module is untyped.
# pyright: reportOptionalMemberAccess=false, reportArgumentType=false
# pyright: reportAttributeAccessIssue=false

import math
import time
from collections.abc import Callable
from typing import TYPE_CHECKING, Any

import warp as wp

wp.config.log_level = wp.LOG_WARNING  # set before newton starts warp: no banner

import newton
import numpy as np

from robot.control.settings import Settings
from robot.overlays import ArmOverlays
from robot.robots.robot import Robot
from robot.stream import Rate

if TYPE_CHECKING:
    from robot.play.playground import Playground

DT = 1e-3  # physics step
# Ten LOX steps fit one 50 Hz control cycle.
# Featherstone's penalty limit springs need the shorter step.
STEPS = {"lox": 2e-3}
PHYSICS_SHARE = 0.75  # reserve a quarter of each cycle for input and rendering
KP, KD = 60.0, 3.0  # a torque motor's driver position loop, N·m/rad and N·m·s/rad (est)
# Raw register values the dashboard reads slowly, as the STS3215 reports them.
CONSTANT = {
    "Protection_Current": 500,
    "Overload_Torque": 80,
    "Max_Temperature_Limit": 70,
    "Present_Voltage": 121,
}

Targets = Callable[[float], dict[str, float]]


def sweep(robot: Robot) -> Targets:
    """A fake leader slowly sweeping each joint over 80 % of its range."""

    def targets(t: float) -> dict[str, float]:
        out = {}
        for i, joint in enumerate(robot.joints):
            swing = 0.4 * (joint.range[1] - joint.range[0])
            out[f"{joint.name}.pos"] = joint.centre + swing * math.sin(
                t * (0.15 + 0.07 * i) + i
            )
        return robot.limit_targets(out)

    return targets


class SimBus:
    def __init__(
        self,
        robot: Robot,
        payload: float = 0.0,
        viewer: newton.viewer.ViewerBase | None = None,
        targets: Targets | None = None,
        solver: str = "featherstone",
        play: "Playground | None" = None,
    ) -> None:
        self.robot, self.joints = robot, list(robot.joints)
        self.actuators = [joint.actuator for joint in self.joints]
        self.motors = {joint.name: i + 1 for i, joint in enumerate(self.joints)}
        # Kamino can step closed kinematic loops; Featherstone takes a tree.
        # Kinematic has no dynamics: each read poses the joints at their goals.
        self.kinematic = solver == "kinematic"
        self.closed = solver in ("kamino", "lox", "kinematic")
        self.dt = STEPS.get(solver, DT)
        gpu = wp.get_cuda_device_count() and not self.kinematic
        self.device = "cuda" if gpu else "cpu"
        self.play = play
        self.model = robot.model(
            payload, self.closed, self.device, play.build if play else None
        )
        # Each hinge's coordinate by name; the robot's joints come first.
        starts = self.model.joint_q_start.numpy()
        self.dof = {
            label.split("/")[-1]: int(starts[i])
            for i, label in enumerate(self.model.joint_label)
            if starts[i + 1] > starts[i]
        }
        n = len(self.joints)
        names = [joint.name for joint in self.joints]
        if sorted(self.dof, key=lambda name: self.dof[name])[:n] != names:
            raise ValueError(f"{robot.name}: model joints {list(self.dof)} ≠ {names}")
        self.state, self._next = self.model.state(), self.model.state()
        self.control = self.model.control()
        newton.eval_fk(self.model, self.model.joint_q, self.model.joint_qd, self.state)
        if play:
            play.settle(self.model, self.state)
        self.overlays = (
            play.overlays
            if play
            else ArmOverlays(robot.fingertips, self.model.body_label)
        )
        # Without dynamics the props stay where they are: nothing to collide.
        self.pipeline = (
            newton.CollisionPipeline(self.model)
            if play and not self.kinematic
            else None
        )
        self.contacts = self.pipeline.contacts() if self.pipeline else None
        if self.kinematic:
            self.solver = None
        elif self.closed:
            # PADMM never converges on redundant loop constraints such as the
            # arm's four rods and runs all its iterations; LOX solves them
            # directly in one or two, needing the sparse Jacobian.
            kamino = newton.solvers.SolverKamino
            options = {"dynamics_solver": "lox", "sparse_jacobian": True}
            config = kamino.Config.from_model(
                self.model, **(options if solver == "lox" else {})
            )
            self.solver = kamino(self.model, config=config)
            # Keep the pose eval_fk made (any loop is consistent there); the
            # default reset would put every body back on its own origin.
            reset = newton.solvers.SolverKamino.ResetConfig
            keep = reset.Preserve()
            self.solver.reset(
                state=self.state,
                config=reset(body_poses=keep, body_velocities=keep, base_pose=keep),
            )
        else:
            self.solver = newton.solvers.SolverFeatherstone(self.model)
        self.graph = None
        if self.device == "cuda":  # one launch per step instead of dozens
            with wp.ScopedCapture() as capture:
                self._advance(self.dt)
                self.state.assign(self._next)
            self.graph = capture.graph
        self.goal = self.model.joint_q.numpy()[:n].astype(float)
        self.horn = self.goal.copy()  # servo horns, in joint space
        self.torque = np.zeros_like(self.goal)
        self.deflection = np.zeros_like(self.goal)  # horn to joint, horn side
        self.step_ms = 0.0  # physics time per step, smoothed
        self.time = 0.0
        self._clock: float | None = None
        self._period = 1 / 50
        self._remainder = 0.0
        self.dropped = 0.0
        self.realtime = 1.0
        self._wall_window = 0.0
        # Reads and physics steps per second of wall clock.
        self.reads, self.steps = Rate(), Rate()
        self.viewer, self.targets = viewer, targets or sweep(robot)
        if viewer:
            viewer.set_model(self.model)

    def _torque_request(self, q: np.ndarray, spin: np.ndarray) -> np.ndarray:
        """Position feedback before the torque and speed limits."""
        n = len(self.goal)
        return KP * (self.goal - q[:n]) - KD * spin[:n]

    def _joint_state(self) -> tuple[np.ndarray, np.ndarray]:
        return self.state.joint_q.numpy(), self.state.joint_qd.numpy()

    def _motors(
        self, dt: float, state: tuple[np.ndarray, np.ndarray] | None = None
    ) -> np.ndarray:
        """Each actuator's torque at its joint, in joint space."""
        return self._direct_motors(
            dt, state or self._joint_state(), len(self.actuators)
        )

    def _direct_motors(self, dt, state, count, step_limits=None, preload=None):
        """Run the direct drives, leaving any coupled transmission to its subclass."""
        q, qd = state
        spin = self._motor_speeds(qd)
        request = self._torque_request(q, spin)
        tau = np.zeros_like(self.goal)
        for i, a in enumerate(self.actuators[:count]):
            if a.stiffness is None:
                tau[i] = request[i]
                if tau[i] * spin[i] > 0:  # back-EMF: none left at no-load speed
                    top = a.drive_limit(abs(spin[i]))
                    tau[i] = min(max(tau[i], -top), top)
            else:
                # The horn's angle at the joint; a tendon loop also winds with
                # the joint it wraps.
                wrap = q[self.dof[a.coupled]] if a.coupled else 0.0
                cable, target = q[i] + wrap, self.goal[i] + wrap
                if preload is not None:
                    target += preload.get(i, 0.0) / a.stiffness
                step = (
                    step_limits[i] if step_limits and i in step_limits else a.speed * dt
                )
                self.horn[i] += min(max(target - self.horn[i], -step), step)
                tau[i] = a.stiffness * (self.horn[i] - cable)
                if abs(tau[i]) > a.peak:  # stalled: the load winds the horn back
                    tau[i] = math.copysign(a.peak, tau[i])
                    self.horn[i] = cable + tau[i] / a.stiffness
                self.deflection[i] = (self.horn[i] - cable) * a.ratio
            tau[i] = min(max(tau[i], -a.peak), a.peak)
        return tau

    def _motor_speeds(self, qd: np.ndarray) -> np.ndarray:
        """How fast each motor turns, in its joint's radians per second."""
        return qd[: len(self.goal)]

    def _joint_forces(
        self,
        motors: np.ndarray,
        dt: float = 0.0,
        state: tuple[np.ndarray, np.ndarray] | None = None,
    ) -> np.ndarray:
        """Every hinge's torque; a subclass adds what isn't a motor."""
        tau = np.zeros(self.model.joint_dof_count)
        tau[: len(motors)] = motors
        return tau

    def scalars(self) -> dict[str, float]:
        """Extra readings for the viewer, e.g. a load cell."""
        return {}

    def _advance(self, dt: float) -> None:
        self.state.clear_forces()
        if self.pipeline:
            self.pipeline.collide(self.state, self.contacts)
        self.solver.step(self.state, self._next, self.control, self.contacts, dt)

    def _close_loops(self, q: np.ndarray) -> None:
        """Pose a closed model's loop hinges in `q` to match its joints."""

    def pose(self) -> None:
        """Kinematic: the joints straight at their goals, loops closed by FK."""
        q = self.state.joint_q.numpy()
        q[: len(self.goal)] = self.goal
        self._close_loops(q)
        self.state.joint_q.assign(q)
        newton.eval_fk(self.model, self.state.joint_q, self.state.joint_qd, self.state)

    def step(self, dt: float | None = None) -> None:
        """Advance one physics step, the solver's own `dt` unless given."""
        dt = self.dt if dt is None else dt
        if self.kinematic:
            self.pose()
            self.time += dt
            return
        # One pair of device reads for the motor controller and linkage together.
        state = self._joint_state()
        self.torque = self._motors(dt, state)
        forces = self._joint_forces(self.torque, dt, state)
        self.control.joint_f.assign(forces.astype(np.float32))
        if self.graph:
            assert dt == self.dt, "the captured step has a fixed dt"
            wp.capture_launch(self.graph)
        else:
            self._advance(dt)
            self.state, self._next = self._next, self.state
        self.time += dt

    def positions(self) -> dict[str, float]:
        q = self.state.joint_q.numpy()
        return {f"{j.name}.pos": j.to_units(q[i]) for i, j in enumerate(self.joints)}

    def read(self) -> tuple[dict[str, float], dict[str, float]]:
        """Catch the physics up with the wall clock, then report like a bus."""
        now = time.perf_counter()
        self.reads.tick(now)
        elapsed = now - self._clock if self._clock is not None else 0.0
        self._clock = now
        if self.kinematic:
            self.step(elapsed)
            self.step_ms = (time.perf_counter() - now) * 1000
            return self._report()

        # Never spend the next several reads catching up on an old command.
        # Keep fractional steps, but discard whole steps that miss the budget.
        due = self._remainder + elapsed
        count = int(due / self.dt)
        self._remainder = due - count * self.dt
        deadline = now + PHYSICS_SHARE * self._period
        steps = 0
        while steps < count:
            self.step()
            steps += 1
            if self.graph:
                wp.synchronize_device(self.device)
            end = time.perf_counter()
            if end >= deadline:
                break
        self.steps.tick(now, steps)
        self.dropped += (count - steps) * self.dt
        if steps:
            ms = (end - now) * 1000 / steps
            self.step_ms = 0.9 * self.step_ms + 0.1 * ms if self.step_ms else ms
        if elapsed:
            # Weight by wall time so a short read cannot hide a long stall.
            self._wall_window = 0.9 * self._wall_window + elapsed
            self.realtime += (
                steps * self.dt - self.realtime * elapsed
            ) / self._wall_window
        return self._report()

    def _report(self) -> tuple[dict[str, float], dict[str, float]]:
        # Sample before drawing so the twin sees this cycle's leader pose.
        targets = self.targets(self.time)
        self._play()
        self._render()
        return self.positions(), targets

    def send(self, goal: dict[str, float]) -> dict[str, float]:
        # The load limiter may have held one joint of a coupled pair.
        goal = self.robot.limit_targets(goal)
        for i, joint in enumerate(self.joints):
            self.goal[i] = joint.to_angle(goal[f"{joint.name}.pos"])
        return goal

    def sync_read(self, data_name: str, *, normalize: bool = True) -> dict[str, Any]:
        """STS3215-style raw registers; load is ‰ of peak, the limit continuous."""
        qd = self.state.joint_qd.numpy() if data_name == "Present_Velocity" else None
        values: dict[str, Any] = {}
        for i, joint in enumerate(self.joints):
            a = joint.actuator
            load = int(1000 * self.torque[i] / a.peak)
            limit = int(1000 * a.continuous / a.peak)
            values[joint.name] = {
                "Present_Load": load,
                "Present_Current": abs(load) // 2,
                "Present_Temperature": 35,
                "Present_Velocity": int(qd[i] * a.counts) if qd is not None else 0,
                "Torque_Limit": limit,
                "Max_Torque_Limit": limit,
                "Status": 32 if abs(load) >= limit else 0,  # saturated
            }.get(data_name, CONSTANT.get(data_name, 0))
        return values

    def configure_overlays(self, settings: Settings) -> None:
        self._period = 1 / settings.fps
        self.overlays.configure(settings)

    def _play(self) -> None:
        if self.play:
            self.play.update(self.time, self.state.body_q.numpy())

    def _draw_extras(self) -> None:
        """Draw robot-specific parts that change shape with the pose."""

    def _render(self) -> None:
        if not self.viewer:
            return
        self.viewer.begin_frame(self.time)
        self.viewer.log_state(self.state)
        self._draw_extras()
        if self.play:
            self.play.draw()
            readings = self.play.scalars()
        else:
            readings = self.overlays.frame(self.time, self.state.body_q.numpy())
        # Without dynamics there are no torques or deflections to draw.
        dynamic = () if self.kinematic else self.joints
        for i, joint in enumerate(dynamic):
            torque = float(self.torque[i])
            self.viewer.log_scalar(f"torque/{joint.name}", torque)
            if joint.actuator.plot_load:
                self.viewer.log_scalar(
                    f"motor_load/{joint.name}", abs(torque) / joint.actuator.ratio
                )
            if joint.actuator.stiffness is not None:
                deflection = math.degrees(self.deflection[i])
                self.viewer.log_scalar(f"deflection/{joint.name}", deflection)
        scalars = self.scalars() | readings
        for name, value in scalars.items():
            self.viewer.log_scalar(name, value)
        self.viewer.log_scalar("sim/step_ms", self.step_ms)
        self.viewer.log_scalar("rate/control", self.reads.hz)
        if not self.kinematic:
            self.viewer.log_scalar("rate/physics", self.steps.hz)
            self.viewer.log_scalar("sim/realtime", self.realtime)
            self.viewer.log_scalar("sim/dropped_s", self.dropped)
        self.viewer.end_frame()
