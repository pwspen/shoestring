"""An SO-101 leader as a target source for the simulated four-rod arm."""

import json
import math
import shlex
import subprocess
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from typing import TYPE_CHECKING

from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

from robot.robots import so100
from robot.robots.robot import Robot

if TYPE_CHECKING:
    from robot.sim import Targets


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


# SO-101 new-calibration URDF axes in the extended frame: pan about -Z,
# lift/elbow/pitch about +Y, tool roll about -X. The arm folds about +Y.
DIRECTION = {
    "shoulder_pan": -1,
    "shoulder_lift": -1,
    "elbow_flex": 1,
    "wrist_flex": -1,
    "wrist_roll": -1,
}


def arm_targets(robot: Robot, action: dict[str, float]) -> dict[str, float]:
    """Match calibrated endpoints and centres. The extra roll stays neutral."""
    goals = {}
    for joint in robot.joints:
        key = f"{joint.name}.pos"
        lo, hi = joint.range
        if joint.name == "forearm_roll":
            value = joint.centre
        elif joint.name == "gripper":
            value = action[key]  # already 0–100 % open
        else:
            value = joint.centre + DIRECTION[joint.name] * action[key] * (hi - lo) / 200
        if not math.isfinite(value):
            raise ValueError(f"Invalid SO-101 reading for {joint.name}")
        goals[key] = min(hi, max(lo, value))
    return goals


@contextmanager
def so101_targets(
    robot: Robot, port: str | None, leader_id: str | None
) -> Iterator["Targets"]:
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
        yield lambda _: arm_targets(robot, leader.get_action())
    finally:
        leader.bus.disconnect(disable_torque=False)
