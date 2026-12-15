"""An SO-101 leader as a target source for the simulated four-rod arm."""

import json
import math
import shlex
import subprocess
from collections.abc import Iterator, Mapping
from contextlib import contextmanager
from pathlib import Path

from lerobot.motors import MotorCalibration
from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

from robot.robots import so100, so101
from robot.robots.robot import Robot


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
    applied the saved homing offset. Only the jaw uses the recorded travel."""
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
            pose[name] = so101.JAW_OPEN * min(1.0, max(0.0, fraction))
        else:
            angle = (reading - 2047) * math.tau / 4095
            pose[name] = -angle if cal.drive_mode else angle
    return pose


def arm_targets(robot: Robot, pose: dict[str, float]) -> dict[str, float]:
    """Invert the link alignment before applying the big arm's stops."""
    goals = {}
    for joint in robot.joints:
        name = joint.name
        lo, hi = joint.range
        if name == "forearm_roll":
            value = goals["shoulder_pan.pos"]
        elif name == "gripper":
            value = 100 * pose[name] / so101.JAW_OPEN
        else:
            sign, offset = so101.LIKE_ARM[name]
            value = joint.to_units(sign * (pose[name] - offset))
        goals[f"{name}.pos"] = min(hi, max(lo, value))
    return robot.limit_targets(goals)


class LeaderTargets:
    """One USB sample per cycle, shared with the twin before limiting."""

    def __init__(self, robot: Robot, leader: SO101Leader):
        self.robot, self.leader = robot, leader
        self.pose: dict[str, float] = {}

    def __call__(self, t: float) -> dict[str, float]:
        raw = self.leader.bus.sync_read(
            "Present_Position",
            normalize=False,
            num_retry=self.leader.config.num_read_retries,
        )
        self.pose = leader_pose(raw, self.leader.calibration)
        return arm_targets(self.robot, self.pose)


@contextmanager
def so101_targets(
    robot: Robot, port: str | None, leader_id: str | None
) -> Iterator[LeaderTargets]:
    """Open in the control child so a dashboard restart releases and reopens USB."""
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

    # Use the bus handshake without reconfiguring the motors or writing a
    # calibration. Only release torque after verifying the saved calibration.
    leader.bus.connect()
    try:
        if not leader.is_calibrated:
            raise SystemExit(
                f"Leader calibration mismatch. Check --leader-id or run {calibrate}"
            )
        leader.disable_torque()
        print(f"SO-101 leader on {device} driving simulated {robot.name}.")
        yield LeaderTargets(robot, leader)
    finally:
        leader.bus.disconnect(disable_torque=False)
