"""The SO-100 follower, driven from an SO-100 leader over lerobot.

Its URDF and meshes (TheRobotStudio/SO-ARM100, at a pinned commit) are
downloaded once into ~/.cache/robot/ and become the Newton model that the live
view poses and `sim --robot so100` steps. Units are lerobot's: degrees from the
middle of each joint's calibrated range, the gripper 0–100 % open. The arms are
found by USB serial number, saved in ports.json by `setup`.
"""

# Newton types its arrays Optional; the calls here follow its examples.
# pyright: reportOptionalMemberAccess=false

import argparse
import json
import logging
import math
import re
import subprocess
import sys
import time
import urllib.request
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from typing import TYPE_CHECKING

from lerobot.robots.so_follower import SO100Follower, SO100FollowerConfig
from lerobot.teleoperators.so_leader import SO100Leader, SO100LeaderConfig
from serial.tools import list_ports

from robot.control.gripper import overshoot
from robot.robots.robot import DEG, Actuator, Extra, Joint, Loop, Robot

if TYPE_CHECKING:
    import newton

# At the repo root; uv installs this package editable, so __file__ stays in src/.
CONFIG = Path(__file__).resolve().parents[3] / "ports.json"
BIN = Path(sys.executable).parent
FOLLOWER_ID = "follower"
LEADER_ID = "leader"

COMMIT = "141aea7bcac2744d92998e30268c413202a56f96"
SOURCE = f"https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/{COMMIT}/Simulation/SO100"
CACHE = Path.home() / ".cache" / "robot" / f"so100-{COMMIT[:7]}"
MESHES = [
    f"{part}{suffix}"
    for part in (
        "Base",
        "Rotation_Pitch",
        "Upper_Arm",
        "Lower_Arm",
        "Wrist_Pitch_Roll",
        "Fixed_Jaw",
    )
    for suffix in ("", "_Motor")
] + ["Moving_Jaw"]

# STS3215 at 12 V through its 1:345 gearbox, straight on each joint: stall as
# peak (datasheet 30 kg·cm), a third of it sustained, no-load speed. The
# position loop's stiffness is an estimate. lerobot caps the gripper at 50 %.
SERVO = Actuator(peak=2.9, continuous=1.0, speed=6.0, stiffness=15.0)
GRIP = Actuator(peak=2.9, continuous=1.45, speed=6.0, stiffness=15.0)
JAW_OPEN = 1.7  # URDF jaw angle at 100 % open; closed is its 0

# lerobot's zero against the URDF's own: `zero` is the URDF angle at lerobot 0,
# started at the middle of the URDF limits, and a negative gain turns the other
# way. Only shoulder_pan's sign has been checked against the real arm. A joint
# that turns the wrong way or sits offset in the view is fixed here. The ranges
# are what the simulated leader sweeps, inside the URDF limits.
JOINTS = (
    Joint("shoulder_pan", SERVO, (-110.0, 110.0), gain=-DEG),
    Joint("shoulder_lift", SERVO, (-100.0, 100.0), zero=1.75),
    Joint("elbow_flex", SERVO, (-90.0, 90.0), zero=-1.57),
    Joint("wrist_flex", SERVO, (-100.0, 100.0), zero=-0.65),
    Joint("wrist_roll", SERVO, (-150.0, 150.0)),
    Joint("gripper", GRIP, (0.0, 100.0), gain=100 / JAW_OPEN),
)
HAND = "gripper"  # the URDF link that carries a payload

# At zero pan the URDF reaches along −y.
FACING = -math.pi / 2
# For an SO-100 that copies the next arm's pose (robot.arm, play/twin.py): its
# URDF angle is sign × the arm's joint angle (rad) + offset, so that, turned to
# face the arm's way, its upper arm, forearm, hand and jaw hinge point where
# the arm's do. Measured from the URDF's joint positions and axes and checked
# by tests/play/twin_test.py. The gripper goes by % open; forearm roll has no
# counterpart.
LIKE_ARM = {
    "shoulder_pan": (1.0, 0.0),
    "shoulder_lift": (-1.0, 3.1270),
    "elbow_flex": (1.0, -2.8593),
    "wrist_flex": (-1.0, -0.6093),
    "wrist_roll": (-1.0, math.pi / 2),
}


def _fetch(url: str, path: Path) -> None:
    if path.exists():
        return
    print(f"Downloading SO-100 model: {path.name}")
    path.parent.mkdir(parents=True, exist_ok=True)
    with urllib.request.urlopen(url, timeout=30) as response:
        data = response.read()
    part = path.with_name(path.name + ".part")
    part.write_bytes(data)
    part.rename(path)


def fetch() -> Path:
    """Download what's missing; the path of a URDF Newton can read."""
    for name in ["so100.urdf", *(f"assets/{mesh}.stl" for mesh in MESHES)]:
        _fetch(f"{SOURCE}/{name}", CACHE / name)
    fixed = CACHE / "so100.newton.urdf"
    if not fixed.exists():
        # Some <collision> blocks are closed by </visual>, which isn't XML; they
        # only repeat the visual meshes anyway.
        text = (CACHE / "so100.urdf").read_text()
        text = re.sub(
            r"<collision>.*?</(?:collision|visual)>", "", text, flags=re.DOTALL
        )
        fixed.write_text(text)
    return fixed


def model(
    payload: float = 0.0,
    closed: bool = False,
    device: str = "cpu",
    extra: Extra | None = None,
) -> "newton.Model":
    """The URDF as a Newton model, at lerobot's zero, `payload` kg in the hand;
    `extra` adds to the builder last."""
    import newton

    logging.getLogger("trimesh").setLevel(logging.ERROR)  # it misses scipy, harmlessly
    builder = newton.ModelBuilder(up_axis=newton.Axis.Z)
    builder.add_urdf(str(fetch()), floating=False, enable_self_collisions=False)
    n = builder.joint_dof_count
    builder.joint_armature[:] = [1e-3] * n
    builder.joint_damping[:] = [0.05] * n
    bodies = [label.split("/")[-1] for label in builder.body_label]
    builder.body_mass[bodies.index(HAND)] += payload
    joints = [label.split("/")[-1] for label in builder.joint_label]
    expected = [joint.name for joint in JOINTS]
    if joints[-len(JOINTS) :] != expected:
        raise ValueError(f"URDF joints {joints} don't end with {expected}")
    if extra:
        extra(builder)
    model = builder.finalize(device=device)
    q = model.joint_q.numpy()  # the fixed base has none, so the joints come first
    q[: len(JOINTS)] = [joint.to_angle(joint.centre) for joint in JOINTS]
    model.joint_q.assign(q)
    return model


def usb_ports() -> dict[str, str]:
    """Map USB serial number (or device path if the board has none) -> device path."""
    return {
        p.serial_number or p.device: p.device
        for p in list_ports.comports()
        if p.vid is not None
    }


def wait_for(prompt: str) -> None:
    input(f"{prompt} then press Enter... ")
    time.sleep(0.5)


def setup() -> None:
    wait_for("Plug in BOTH arms")
    before = usb_ports()
    if len(before) < 2:
        all_ports = [p.device for p in list_ports.comports()]
        sys.exit(
            f"Expected 2 USB serial ports, found {len(before)}: {list(before.values())}\n"
            f"All serial ports on this machine: {all_ports}\n"
            "Check that this runs on the computer the arms are plugged into, that the\n"
            "USB-C cable carries data (not charge-only), and that each board is powered."
        )

    wait_for("Unplug the LEADER arm's USB cable")
    after = usb_ports()
    gone = set(before) - set(after)
    if len(gone) != 1:
        sys.exit(f"Expected exactly one port to disappear, {len(gone)} did. Try again.")
    leader = gone.pop()
    remaining = set(after) & set(before)
    if len(remaining) != 1:
        sys.exit(
            f"Expected exactly one remaining port, found {len(remaining)}. Unplug other USB serial devices."
        )
    follower = remaining.pop()

    CONFIG.write_text(
        json.dumps({"leader": leader, "follower": follower}, indent=2) + "\n"
    )
    print(f"Leader:   {before[leader]} (serial {leader})")
    print(f"Follower: {before[follower]} (serial {follower})")
    print(f"Saved to {CONFIG.name}. Plug the leader back in.")


def resolve_ports() -> tuple[str, str]:
    """Return (follower, leader) device paths, looked up by saved USB serial number."""
    if not CONFIG.exists():
        print("No saved ports yet, running setup first.\n")
        setup()
        wait_for("Plug the leader back in")
    saved = json.loads(CONFIG.read_text())
    ports = usb_ports()
    missing = [name for name in ("follower", "leader") if saved[name] not in ports]
    if missing:
        sys.exit(
            f"Not connected: {', '.join(missing)}. Check cables or rerun `uv run main setup`."
        )
    return ports[saved["follower"]], ports[saved["leader"]]


def connect(device: SO100Follower | SO100Leader) -> None:
    """Connect without lerobot's calibration prompt, which a supervised child
    can't answer. If the motors don't match the calibration file (e.g. a killed
    run left the gripper's limits widened), write the file to them, as pressing
    Enter at that prompt does."""
    device.connect(calibrate=False)
    if device.is_calibrated:
        return
    if not device.calibration:
        device.disconnect()
        sys.exit(
            f"No calibration for the {device.id} arm, run `uv run main calibrate`."
        )
    print(
        f"The {device.id} arm's motors don't match its calibration file, rewriting them."
    )
    device.bus.disable_torque()
    device.bus.write_calibration(device.calibration)
    device.configure()  # puts torque back the way connect left it


def calibrate() -> None:
    follower, leader = resolve_ports()
    for args in (
        [
            "--robot.type=so100_follower",
            f"--robot.port={follower}",
            f"--robot.id={FOLLOWER_ID}",
        ],
        [
            "--teleop.type=so100_leader",
            f"--teleop.port={leader}",
            f"--teleop.id={LEADER_ID}",
        ],
    ):
        if code := subprocess.call([str(BIN / "lerobot-calibrate"), *args]):
            sys.exit(code)


@contextmanager
def live(args: argparse.Namespace) -> Iterator[Loop]:
    """Both arms connected; the follower's bus, a read of (position, leader
    target) and a send, for the control loop. Disconnects afterwards, which
    turns the follower's torque off."""
    follower_port, leader_port = resolve_ports()
    follower = SO100Follower(SO100FollowerConfig(port=follower_port, id=FOLLOWER_ID))
    leader = SO100Leader(SO100LeaderConfig(port=leader_port, id=LEADER_ID))
    connect(follower)
    try:
        connect(leader)
    except BaseException:
        follower.disconnect()
        raise
    try:
        with overshoot(follower.bus, args.grip_overshoot / 100):
            yield (
                follower.bus,
                lambda: (follower.get_observation(), leader.get_action()),
                follower.send_action,
            )
    finally:
        leader.disconnect()
        follower.disconnect()


ROBOT = Robot("so100", JOINTS, model, live=live, prepare=resolve_ports)
