"""An SO-101 leader as a target source for the simulated four-rod arm."""

import json
import math
import shlex
import subprocess
from collections.abc import Iterator, Mapping
from contextlib import contextmanager
from pathlib import Path
from typing import TYPE_CHECKING

from lerobot.motors import MotorCalibration
from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig
from lerobot.utils.constants import HF_LEROBOT_CALIBRATION, TELEOPERATORS

from robot.robots import desk, so100, so101, wrist
from robot.robots.manual import Manual
from robot.robots.replay import Recorder, Replay
from robot.robots.robot import Robot

if TYPE_CHECKING:
    from robot.robots.cartesian import Cartesian
    from robot.robots.workspace import Workspace


def _saved_config() -> Path:
    """A linked checkout may share the main checkout's machine-local setup."""
    local = so100.CONFIG
    if local.exists() or not (local.parent / ".git").is_file():
        return local
    try:
        common = subprocess.check_output(
            ["git", "rev-parse", "--path-format=absolute", "--git-common-dir"],
            cwd=local.parent,
            text=True,
            stderr=subprocess.DEVNULL,
        ).strip()
    except (OSError, subprocess.CalledProcessError):
        return local
    return Path(common).parent / local.name


def leader_port(port: str | None) -> str:
    """Resolve only the saved leader. Never guess from a lone USB device."""
    if port:
        return port
    config = _saved_config()
    if config.is_file():
        serial = json.loads(config.read_text()).get("leader")
        device = so100.usb_ports().get(serial)
        if device:
            return device
        raise SystemExit(
            "Saved leader not connected. Check USB or specify --leader-port DEVICE."
        )
    raise SystemExit(
        "No saved leader. Run `uv run lerobot-find-port` to identify it, "
        "then add --leader-port DEVICE. No follower is needed."
    )


def leader_pose(
    raw: Mapping[str, float], calibration: Mapping[str, MotorCalibration]
) -> dict[str, float]:
    """Homed STS3215 counts to SO-101 URDF radians. The servo has already
    applied the saved homing offset. Only the trigger uses the recorded travel."""
    pose = {}
    for name in (*so101.LIKE_ARM, "gripper"):
        reading, cal = raw[name], calibration[name]
        if not math.isfinite(reading):
            raise ValueError(f"Invalid SO-101 reading for {name}")
        if name == "gripper":
            if cal.range_max <= cal.range_min:
                raise ValueError("Invalid SO-101 gripper calibration")
            fraction = (reading - cal.range_min) / (cal.range_max - cal.range_min)
            if cal.drive_mode:
                fraction = 1 - fraction
            pose[name] = so101.TRIGGER_OPEN * min(1.0, max(0.0, fraction))
        else:
            angle = (reading - 2047) * math.tau / 4095
            pose[name] = -angle if cal.drive_mode else angle
    return pose


TRIPOD_DIGITS = ("thumb", "pair")


def arm_targets(
    robot: Robot,
    pose: dict[str, float],
    *,
    orientation: bool = False,
    trims: Mapping[str, float] | None = None,
) -> dict[str, float]:
    """Invert the link alignment before applying the big arm's stops."""
    goals = {}
    angles = {}
    if orientation:
        angles = dict(
            zip(
                ("forearm_roll", "wrist_flex", "wrist_deviation"),
                wrist.solve(pose),
                strict=True,
            )
        )
    opening = pose["gripper"] / so101.TRIGGER_OPEN
    # Half open is pinch. Spread in place before the last quarter curls.
    outward = max(0, 2 * opening - 1)
    spread = min(1, max(outward, 2 - 4 * opening))
    inward = max(0, 1 - 4 * opening)
    for joint in robot.joints:
        name = joint.name
        lo, hi = joint.range
        if name in angles:
            value = joint.to_units(angles[name])
        elif name == "forearm_roll":
            value = joint.to_units(so101.aligned("wrist_roll", pose["wrist_roll"]))
        elif name == "wrist_deviation":
            value = 0.0
        elif name == "splay":
            value = hi * spread
        elif name in TRIPOD_DIGITS:
            value = hi * outward + lo * inward
        else:
            value = joint.to_units(so101.aligned(name, pose[name]))
        value = min(hi, max(lo, value))
        goals[f"{name}.pos"] = value + (trims.get(name, 0) if trims else 0)
    return robot.limit_targets(goals)


class LeaderTargets:
    """One leader sample per cycle, shared with the twin before limiting."""

    def __init__(
        self, robot: Robot, leader: SO101Leader | None, wrist: str = "orientation"
    ):
        self.orientation = wrist == "orientation"
        self.manual = Manual(robot)
        self.trims = self.manual.values()
        self.robot, self.leader = robot, leader
        self.pose: dict[str, float] = {}
        self.cartesian: Cartesian | Workspace | None = None
        self.replay: Replay | None = None
        self.recording: Recorder | None = None

    def configure(self, calibration: Path, cartesian: bool, workspace: bool) -> None:
        if workspace:
            from robot.robots import workspace_profile
            from robot.robots.workspace import Workspace

            plane = desk.load(calibration)
            profile = workspace_profile.load(calibration)
            self.cartesian = Workspace(
                workspace_profile.Handle(plane), profile, orientation=self.orientation
            )
        elif cartesian:
            from robot.robots.cartesian import Cartesian

            self.cartesian = Cartesian(desk.load(calibration))

    def read_pose(self) -> dict[str, float]:
        assert self.leader is not None
        raw = self.leader.bus.sync_read(
            "Present_Position",
            normalize=False,
            num_retry=self.leader.config.num_read_retries,
        )
        return leader_pose(raw, self.leader.calibration)

    def __call__(self, t: float) -> dict[str, float]:
        self.pose = self.replay.pose(t) if self.replay else self.read_pose()
        if self.recording:
            self.recording.add(t, self.pose)
        self.trims = self.manual.values()
        trims = self.trims.copy()
        # Workspace chooses its own roll, so apply that trim after IK.
        roll = (
            trims.pop("forearm_roll")
            if self.cartesian and self.cartesian.solves_roll
            else 0
        )
        direct = arm_targets(
            self.robot, self.pose, orientation=self.orientation, trims=trims
        )
        if self.cartesian:
            goal = self.cartesian.targets(self.pose, direct)
            if roll:
                goal["forearm_roll.pos"] += roll
                goal = self.robot.limit_targets(goal)
            direct = goal
        self.manual.goal = direct
        return direct


@contextmanager
def so101_targets(
    robot: Robot,
    port: str | None,
    leader_id: str | None,
    *,
    cartesian: bool = False,
    workspace: bool = False,
    wrist: str = "orientation",
    replay: Path | None = None,
    record: Path | None = None,
) -> Iterator[LeaderTargets]:
    """Open in the control child so a dashboard restart releases and reopens USB."""
    if replay:
        calibration = (
            HF_LEROBOT_CALIBRATION
            / TELEOPERATORS
            / SO101Leader.name
            / f"{leader_id or so100.LEADER_ID}.json"
        )
        targets = LeaderTargets(robot, None, wrist)
        targets.replay = Replay(replay, calibration if workspace or cartesian else None)
        targets.configure(calibration, cartesian, workspace)
        print(f"Replaying {replay}. Holding the final pose until stopped.")
        yield targets
        return

    device = leader_port(port)
    config = SO101LeaderConfig(
        port=device, id=leader_id or so100.LEADER_ID, use_degrees=False
    )
    leader = SO101Leader(config)
    calibrate = shlex.join(
        [
            "uv",
            "run",
            "lerobot-calibrate",
            "--teleop.type=so101_leader",
            f"--teleop.port={device}",
            f"--teleop.id={config.id}",
        ]
    )
    if not leader.calibration:
        raise SystemExit(
            f"No calibration at {leader.calibration_fpath}. Run {calibrate}"
        )

    targets = LeaderTargets(robot, leader, wrist)
    targets.configure(leader.calibration_fpath, cartesian, workspace)

    # Use the bus handshake without reconfiguring the motors or writing a
    # calibration. Only release torque after verifying the saved calibration.
    leader.bus.connect()
    try:
        if not leader.is_calibrated:
            raise SystemExit(
                f"Leader calibration mismatch. Check --leader-id or run {calibrate}"
            )
        leader.disable_torque()
        print(f"SO-101 leader connected on {device}.")
        if record:
            with record.open("x", buffering=1) as stream:
                targets.recording = Recorder(stream, leader.calibration_fpath)
                print(f"Recording leader motion to {record}.")
                yield targets
        else:
            yield targets
    finally:
        leader.bus.disconnect(disable_torque=False)
