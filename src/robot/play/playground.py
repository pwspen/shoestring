"""What `sim --play` adds to a SimBus: the scene's bodies and string, the
games, and how they're scored and drawn in rerun. See play.md."""

# Newton types its arrays Optional; the calls here follow its examples.
# pyright: reportOptionalMemberAccess=false, reportArgumentType=false

import math
import time

import newton
import numpy as np
import rerun as rr

from robot.play.games import HOLD, RADIUS, Targets, Trail
from robot.play.scene import Scene, point
from robot.robots.robot import Robot
from robot.stream import RATE

SPACING = 0.3  # m at least from one target to the next
SPAN = 0.8  # of each joint's range that targets are drawn from
TRIES = 200  # poses tried for a target clear of the props
TRAIL_RGB = (80, 200, 255)


class Playground:
    """The props, the string, a trail and targets for the fingertip, and how
    many blocks are off the table. `hold` makes each target a hold."""

    def __init__(self, robot: Robot, hold: bool = False, seed: int | None = None):
        if robot.play is None:
            raise ValueError(f"The {robot.name} has no playground")
        self.robot, self.place = robot, robot.play
        self.scene = Scene(robot.play)
        self.hold = HOLD if hold else 0.0
        self.random = np.random.default_rng(seed)
        self.trail = Trail()
        self.targets: Targets | None = None
        self.knocked = 0
        self.notes: list[str] = []  # since the last draw
        self.time, self.body_q = 0.0, np.zeros((0, 7))
        self._drawn = -math.inf

    def build(self, builder: newton.ModelBuilder) -> None:
        self.scene.build(builder)

    def settle(self, model: newton.Model, state: newton.State) -> None:
        """Place what needs the robot's pose, once it's posed."""
        self.scene.settle(model, state)
        self.model, self.scratch = model, model.state()
        names = [label.split("/")[-1] for label in model.body_label]
        self.tip = names.index(self.place.tip)
        self.body_q = state.body_q.numpy()
        self.targets = Targets(self.sample, self.hold)

    def forces(self, state: newton.State) -> None:
        self.scene.forces(self.model, state)

    def tip_at(self, body_q: np.ndarray) -> np.ndarray:
        return point(body_q[self.tip], np.array(self.place.tip_at))

    def sample(self, last: np.ndarray | None) -> np.ndarray:
        """A fingertip position from a random pose, clear of the props and
        `SPACING` from the last target: reachable by construction."""
        q = self.scratch.joint_q.numpy()
        found = self.tip_at(self.body_q)
        for _ in range(TRIES):
            for i, joint in enumerate(self.robot.joints):
                swing = SPAN * (joint.range[1] - joint.range[0]) / 2
                units = joint.centre + self.random.uniform(-swing, swing)
                q[i] = joint.to_angle(units)
            self.scratch.joint_q.assign(q)
            s = self.scratch
            newton.eval_fk(self.model, s.joint_q, s.joint_qd, s)
            found = self.tip_at(s.body_q.numpy())
            far = last is None or np.linalg.norm(found - last) >= SPACING
            if far and self.scene.clear(found):
                break
        return found

    def update(self, t: float, body_q: np.ndarray) -> None:
        """Score a step of the game from the bodies' poses at time `t`."""
        assert self.targets, "settle first"
        self.time, self.body_q = t, body_q
        tip = self.tip_at(body_q)
        self.trail.add(t, tip)
        if note := self.targets.update(t, tip):
            self.notes.append(note)
        knocked = self.scene.knocked(body_q)
        if knocked > self.knocked:
            blocks = len(self.scene.blocks)
            note = f"{knocked} of {blocks} blocks off the table"
            if knocked == blocks:
                note += f", all in {t:.1f} s: Restart for a new tower"
            self.notes.append(note)
        self.knocked = knocked

    def scalars(self) -> dict[str, float]:
        assert self.targets, "settle first"
        return {
            "play/targets": self.targets.done,
            "play/seconds": self.targets.seconds,
            "play/knocked": self.knocked,
        }

    def draw(self) -> None:
        """Into the viewer's frame: the notes, then at most `RATE` times a
        second the trail, the target and the string, under /model/play."""
        assert self.targets, "settle first"
        for note in self.notes:
            rr.log("events", rr.TextLog(note, level="INFO"))
        self.notes = []
        now = time.perf_counter()
        if now - self._drawn < 1 / RATE:
            return
        self._drawn = now
        steps, fade = self.trail.segments(self.time)
        if steps:
            colours = [(*TRAIL_RGB, round(255 * f)) for f in fade]
            rr.log(
                "/model/play/trail",
                rr.LineStrips3D(steps, radii=0.004, colors=colours),
            )
        done = self.targets.progress(self.time)
        colour = (round(230 * (1 - done)), round(200 * done + 40), 60)
        rr.log(
            "/model/play/target",
            rr.Points3D(
                [self.targets.at],
                radii=[RADIUS],
                colors=[colour],
                labels=[str(self.targets.done + 1)],
            ),
        )
        knot = self.scene.knot_at(self.body_q)
        ball = self.body_q[self.scene.tetherball, :3]
        rr.log(
            "/model/play/string",
            rr.LineStrips3D([[knot, ball]], radii=0.003, colors=[(70, 70, 70)]),
        )
