"""What `sim --play` adds to a SimBus: the scene's bodies, the games, and
how they're scored and drawn in rerun, with a reach line under each arm and
an SO-101 twin for scale. See play.md."""

# Newton types its arrays Optional; the calls here follow its examples.
# pyright: reportOptionalMemberAccess=false, reportArgumentType=false

import math
import time

import newton
import numpy as np
import rerun as rr

from robot.control.settings import Settings
from robot.play.games import HOLD, RADIUS, Targets, Trail, reach
from robot.play.scene import Scene
from robot.play.twin import ROOT, Twin
from robot.robots.leader import LeaderTargets
from robot.robots.robot import Robot, point
from robot.stream import STATIC_EVERY, due

SPACING = 0.3  # m at least from one target to the next
SPAN = 0.8  # of each joint's range that targets are drawn from
TRIES = 200  # poses tried for a target clear of the props
LIME = (50, 205, 50)  # the reach lines and their lengths
BLUE = (60, 140, 255)  # trail and base readouts
DROP = 0.05  # m under its pan axis where an arm's reach is shown
TIP_DROP = 0.3  # m under it where its tip speed is, below the reach on screen


def show_reach(path: str, axis: np.ndarray, extent: np.ndarray) -> None:
    """A lime line at base level from `axis` out as far as `extent` reaches,
    and its length, fixed under the axis."""
    line, length = reach(axis, extent)
    rr.log(path, rr.LineStrips3D([line], radii=0.005, colors=[LIME]))
    rr.log(
        f"{path}/length",
        rr.Points3D(
            [axis - (0.0, 0.0, DROP)],
            radii=[0.005],
            colors=[LIME],
            labels=[f"reach\n{length:.2f}m"],
        ),
    )


def show_readout(
    path: str,
    axis: np.ndarray,
    trail: Trail | None,
    t: float,
    clearance: float | None = None,
    *,
    label: str = "tip",
) -> None:
    """Show clearance independently of the optional speed readout."""
    lines = []
    if trail:
        lines.extend(
            [label, f"{trail.speed:.2f} m/s", f"max {trail.fastest(t):.2f} m/s"]
        )
    if clearance is not None:
        lines.append(f"clearance {clearance * 1000:.0f} mm")
    rr.log(
        path,
        rr.Points3D(
            [axis - (0.0, 0.0, TIP_DROP)],
            radii=[0.005],
            colors=[BLUE],
            labels=["\n".join(lines)],
        ),
    )


class Playground:
    """The props, a trail and targets for the fingertip, how many blocks are
    off the table, and things for scale. `hold` makes each target a hold."""

    def __init__(
        self,
        robot: Robot,
        hold: bool = False,
        seed: int | None = None,
        leader: LeaderTargets | None = None,
    ):
        if robot.play is None:
            raise ValueError(f"The {robot.name} has no playground")
        self.robot, self.place = robot, robot.play
        self.scene = Scene(robot.play)
        self.hold = HOLD if hold else 0.0
        self.random = np.random.default_rng(seed)
        self.reach_line = self.tip_trail = False
        self._visible: set[str] = set()
        self.trail = Trail()
        self.targets: Targets | None = None
        self.knocked = 0
        self.notes: list[str] = []  # since the last draw
        self.time, self.body_q = 0.0, np.zeros((0, 7))
        self.joint_q = np.zeros(len(robot.joints))
        self._drawn = self._sent = -math.inf
        self.leader = leader
        self.cartesian = leader.cartesian if leader else None
        self.clearance: float | None = None
        self.twin = None
        self.twin_trail = Trail()  # its fingertip, at the draw rate
        if robot.play.twin:
            try:
                self.twin = Twin(robot.play.twin)
            except OSError as error:  # offline before the first download
                print(f"No SO-101 to show for scale: {error}")

    def configure(self, settings: Settings) -> None:
        self.reach_line = settings.reach_line
        self.tip_trail = settings.tip_trail
        self.trail.seconds = self.twin_trail.seconds = settings.fade_time

    def build(self, builder: newton.ModelBuilder) -> None:
        self.scene.build(builder)

    def settle(self, model: newton.Model, state: newton.State) -> None:
        """Set the games up once the robot is posed."""
        self.model, self.scratch = model, model.state()
        names = [label.split("/")[-1] for label in model.body_label]
        if self.cartesian:
            self.hand = names.index("hand")
        self.tip = names.index(self.place.tip)
        if self.place.other_tip:
            self.other = names.index(self.place.other_tip[0])
            hinge = model.joint_child.numpy().tolist().index(self.other)
            self.other_joint = int(model.joint_q_start.numpy()[hinge])
        self.body_q = state.body_q.numpy()
        self.targets = Targets(self.sample, self.hold)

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
            if self.place.other_tip:
                q[self.other_joint] = q[self.robot.index["gripper"]]
            self.scratch.joint_q.assign(q)
            s = self.scratch
            newton.eval_fk(self.model, s.joint_q, s.joint_qd, s)
            found = self.tip_at(s.body_q.numpy())
            far = last is None or np.linalg.norm(found - last) >= SPACING
            if far and self.scene.clear(found):
                break
        return found

    def update(self, t: float, body_q: np.ndarray, joint_q: np.ndarray) -> None:
        """Score a step of the game from the bodies' poses and the joints'
        angles at time `t`."""
        assert self.targets, "settle first"
        self.time, self.body_q, self.joint_q = t, body_q, joint_q
        if self.cartesian:
            from robot.robots.cartesian import lowest

            self.clearance = (
                lowest(body_q[self.hand], body_q[self.tip], body_q[self.other])
                - self.scene.top
            )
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
        values = {
            "play/targets": self.targets.done,
            "play/seconds": self.targets.seconds,
            "play/knocked": self.knocked,
            "play/speed": self.trail.speed,
            "play/fastest": self.trail.fastest(self.time),
        }

        if self.cartesian and self.clearance is not None:
            values["play/leader_mm"] = 1000 * self.cartesian.clearance
            values["play/arm_mm"] = 1000 * self.clearance
        return values

    def draw(self) -> None:
        """Send notes immediately and update the scene at the draw rate."""
        assert self.targets, "settle first"
        for note in self.notes:
            rr.log("events", rr.TextLog(note, level="INFO"))
        self.notes = []
        now = time.perf_counter()
        if not due(self._drawn, now):
            return
        self._drawn = now
        if now - self._sent >= STATIC_EVERY:
            self._sent = now
            self.send()
        visible: set[str] = set()
        if self.twin:
            if self.leader:
                pose = self.leader.pose
            else:
                angles = {
                    j.name: self.joint_q[i] for i, j in enumerate(self.robot.joints)
                }
                gripper = self.robot.joints[self.robot.index["gripper"]]
                pose = self.twin.from_arm(angles, gripper.to_units(angles["gripper"]))
            posed = self.twin.draw(pose)
            if self.reach_line:
                visible.add(f"{ROOT}/reach")
                show_reach(f"{ROOT}/reach", self.twin.axis, self.twin.extent(posed))
            self.twin_trail.add(self.time, posed[self.twin.handle, :3].copy())
            if self.tip_trail or self.cartesian:
                visible.add(f"{ROOT}/speed")
                show_readout(
                    f"{ROOT}/speed",
                    self.twin.axis,
                    self.twin_trail if self.tip_trail else None,
                    self.time,
                    self.cartesian.clearance if self.cartesian else None,
                    label="handle",
                )
        if self.tip_trail:
            steps, fade = self.trail.segments(self.time)
            if steps:
                visible.add("/model/play/trail")
                colours = [(*BLUE, round(255 * f)) for f in fade]
                rr.log(
                    "/model/play/trail",
                    rr.LineStrips3D(steps, radii=0.004, colors=colours),
                )
        if self.tip_trail or self.clearance is not None:
            visible.add("/model/play/speed")
            show_readout(
                "/model/play/speed",
                np.zeros(3),
                self.trail if self.tip_trail else None,
                self.time,
                self.clearance,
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
        if self.reach_line:
            visible.add("/model/play/reach")
            self._draw_reach()
        # Rerun retains the last sample, including the child distance labels.
        for path in self._visible - visible:
            rr.log(path, rr.Clear.recursive())
        self._visible = visible

    def _draw_reach(self) -> None:
        # Either fingertip can be farthest from the pan axis.
        robot = self.body_q[: self.scene.robot_bodies, :3]
        tips = [self.tip_at(self.body_q)]
        if self.place.other_tip:
            tips.append(
                point(self.body_q[self.other], np.array(self.place.other_tip[1]))
            )
        extent = np.concatenate([robot, tips])
        show_reach("/model/play/reach", np.zeros(3), extent)

    def send(self) -> None:
        """What's logged once: the twin's meshes."""
        if self.twin:
            self.twin.send()
