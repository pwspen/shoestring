"""Independent split arms sharing one Newton solve per physics step."""

import newton
import numpy as np
import warp as wp

from robot.arm import grasp
from robot.arm.model import build
from robot.robots.arm import ARM, ROBOT, limit_targets
from robot.robots.batch import transmission, turret
from robot.sim import KP

JOINTS = tuple(j.name for j in ROBOT.joints)
LAYOUT = (*JOINTS[:6], *grasp.AXES, "bank_roll")
DT = turret.DT


class Batch:
    def __init__(self, worlds, device=None, *, capture=True):
        if ARM.integrated or not ARM.split.enabled:
            raise ValueError("batch requires the six-line arm")
        self.worlds = worlds
        self.device = wp.get_device(device)
        self.steps = 0
        self.model = m = build(ARM, closed=True, device=self.device, worlds=worlds)
        if (
            tuple(m.joint_label) != LAYOUT * worlds
            or m.body_count != len(LAYOUT) * worlds
        ):
            raise ValueError("kernel layout does not match split arm")
        self.state = m.state()
        self.next = m.state()
        self.control = m.control()
        newton.eval_fk(m, m.joint_q, m.joint_qd, self.state)
        k = newton.solvers.SolverKamino
        self.solver = k(
            m,
            config=k.Config.from_model(m, dynamics_solver="lox", sparse_jacobian=True),
        )
        reset = k.ResetConfig
        keep = reset.Preserve()
        self.solver.reset(
            state=self.state,
            config=reset(body_poses=keep, body_velocities=keep, base_pose=keep),
        )
        shape = (worlds, len(LAYOUT))
        self.q = self.state.joint_q.reshape(shape)
        self.v = self.state.joint_qd.reshape(shape)
        self.forces = self.control.joint_f.reshape(shape)
        self.initial = m.joint_q.numpy()[: len(JOINTS)].astype(float)
        self.turret = turret.parameters(m, len(LAYOUT))
        self.lines = transmission.parameters(self.device)
        with wp.ScopedDevice(self.device):
            start = np.tile(self.initial, (worlds, 1))
            self.goal = wp.array(start, dtype=float)
            self.gain = wp.full(worlds, KP, dtype=float)
            self.motion = wp.zeros(worlds, dtype=turret.Motion)
            self.feedback = wp.zeros(worlds, dtype=turret.Feedback)
            self.history = wp.zeros((worlds, transmission.DELAY + 1), dtype=float)
            self.winders = wp.zeros(worlds, dtype=transmission.Winders)
        self.graph = None
        if capture and self.device.is_cuda:
            with wp.ScopedCapture(device=self.device) as graph:
                self._step()
            self.graph = graph.graph

    def send(self, degrees, *, kp=KP):
        """One row per world, in JOINTS order. Scalar or per-world turret stiffness."""
        degrees = np.asarray(degrees, dtype=float)
        gains = np.broadcast_to(kp, (self.worlds,)).astype(np.float32)
        if (
            degrees.shape != (self.worlds, len(JOINTS))
            or not np.isfinite(degrees).all()
        ):
            raise ValueError("expected a finite angle for every world and joint")
        if not np.isfinite(gains).all() or (gains <= 0).any():
            raise ValueError("kp must be finite and positive")
        goals = []
        for row in degrees:
            limited = limit_targets(
                {k + ".pos": x for k, x in zip(JOINTS, row, strict=True)}
            )
            goals.append([j.to_angle(limited[j.name + ".pos"]) for j in ROBOT.joints])
        self.goal.assign(np.array(goals, dtype=np.float32))
        self.gain.assign(gains.copy())
        self.sample()

    def sample(self):
        """After writing limited radians into goal on device, sample command motion."""
        speed = wp.vec3(*(a.speed for a in turret.DRIVES))
        wp.launch(
            turret.sample,
            self.worlds,
            inputs=[self.goal, self.steps, speed, self.motion],
            device=self.device,
        )

    def _step(self):
        wp.launch(
            turret.control,
            self.worlds,
            inputs=[
                self.turret,
                self.state.body_q,
                self.q,
                self.v,
                self.goal,
                self.gain,
                self.motion,
                self.feedback,
                self.forces,
            ],
            device=self.device,
        )
        wp.launch(
            transmission.control,
            self.worlds,
            inputs=[
                self.lines,
                self.q,
                self.v,
                self.goal,
                self.history,
                self.winders,
                self.forces,
            ],
            device=self.device,
        )
        self.state.clear_forces()
        self.solver.step(self.state, self.next, self.control, None, DT)
        self.state.assign(self.next)

    def advance(self, steps=1):
        """Enqueue fixed steps without pacing, rendering or reading back."""
        if steps < 0:
            raise ValueError("negative step count")
        for _ in range(steps):
            if self.graph is None:
                self._step()
            else:
                wp.capture_launch(self.graph)
        self.steps += steps
