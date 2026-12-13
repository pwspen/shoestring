"""Teleoperate an SO-100 follower arm from an SO-100 leader arm.

Usage:
    uv run main setup      # detect which USB port is leader / follower
    uv run main calibrate  # calibrate both arms (once)
    uv run main            # teleoperate, dashboard at http://127.0.0.1:8000/
    uv run main demo       # dashboard with a fake arm, no hardware needed
    uv run main sim        # dashboard on the next arm simulated in Newton + rerun
    uv run main cad [FILE] # compile the arm spec to a SolidCraft script (build/arm.json)
With the dashboard, the loop runs in a child process it can stop and restart.
Options for teleop / demo / sim: --fps N, --port N, --no-dashboard, --no-viewer,
    --log FILE.csv, --load-limit PCT (0 disables), --grip-limit PCT;
    teleop only: --grip-overshoot PCT;
    sim only: --payload KG, --rrd FILE, --no-rerun, --solver featherstone|kamino,
    --rerun ADDRESS (stream to a rerun server, else $RERUN_ADDRESS, see arm/rerun.md)
"""

import argparse
import csv
import json
import os
import subprocess
import sys
import time
from collections.abc import Callable, Mapping
from pathlib import Path

from lerobot.robots.so_follower import SO100Follower, SO100FollowerConfig
from lerobot.teleoperators.so_leader import SO100Leader, SO100LeaderConfig
from lerobot.utils.robot_utils import precise_sleep
from serial.tools import list_ports

from robot.control.demo import DemoBus
from robot.control.gripper import GRIPPER, overshoot
from robot.control.limiter import Limiter
from robot.control.settings import LiveSettings, Settings
from robot.control.telemetry import Bus, Telemetry, log_header, log_row, status_line
from robot.dashboard import viewer
from robot.supervisor import PRINT_INTERVAL, Link, Supervisor, stop_signal

# At the repo root; uv installs this package editable, so __file__ stays in src/.
CONFIG = Path(__file__).resolve().parents[2] / "ports.json"
BIN = Path(sys.executable).parent
FOLLOWER_ID = "follower"
LEADER_ID = "leader"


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


def loop_args(command: str, argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(prog=f"main {command}")
    parser.add_argument("--fps", type=int, default=60, help="control loop rate")
    parser.add_argument("--port", type=int, default=8000, help="dashboard port")
    parser.add_argument("--no-dashboard", action="store_true")
    parser.add_argument(
        "--no-viewer", action="store_true", help="skip the 3D view (and its download)"
    )
    parser.add_argument("--log", type=Path, help="write every snapshot to this CSV")
    parser.add_argument(
        "--load-limit",
        type=float,
        default=95,
        help="hold each joint under this %% of its torque limit, 0 disables",
    )
    parser.add_argument(
        "--grip-limit",
        type=float,
        help="grip force: hold the gripper under this %% instead of --load-limit",
    )
    parser.add_argument(
        "--stall-time",
        type=float,
        default=0.25,
        help="seconds a joint may push over its limit without moving before it's held",
    )
    parser.add_argument(
        "--grip-overshoot",
        type=float,
        default=10,
        help="let the follower gripper close this %% of its range past calibration",
    )
    parser.add_argument(
        "--payload", type=float, default=0.0, help="sim: kg held at the fingertips"
    )
    parser.add_argument(
        "--rrd", type=Path, help="sim: also record the rerun stream here"
    )
    parser.add_argument("--no-rerun", action="store_true", help="sim: no rerun viewer")
    parser.add_argument(
        "--rerun",
        metavar="ADDRESS",
        help="sim: stream to this rerun server (rerun+http://HOST:PORT/proxy) "
        "instead of opening a viewer window; default $RERUN_ADDRESS",
    )
    parser.add_argument(
        "--solver",
        choices=["featherstone", "kamino"],
        default="featherstone",
        help="sim: kamino simulates the elbow rod loop itself (GPU recommended)",
    )
    # Set by the supervisor on the child it runs.
    parser.add_argument("--supervised", action="store_true", help=argparse.SUPPRESS)
    return parser.parse_args(argv)


def initial_settings(args: argparse.Namespace) -> Settings:
    return Settings(args.fps, args.load_limit, args.grip_limit, args.stall_time)


def viewer_files() -> dict[str, Path]:
    """The 3D view's files for the dashboard, or none if they can't be fetched."""
    try:
        return viewer.files()
    except (OSError, SyntaxError) as error:  # ElementTree's ParseError is a SyntaxError
        print(f"3D view unavailable ({error}), the dashboard runs without it.")
        return {}


def control_loop(
    bus: Bus,
    read: Callable[[], tuple[dict[str, float], dict[str, float]]],
    send: Callable[[dict[str, float]], dict[str, float]],
    args: argparse.Namespace,
) -> None:
    """Each cycle: `read` position and leader target, limit, `send` the goal.

    `send` returns the goal actually sent. Supervised, every cycle's telemetry
    goes to the supervisor, which can change rate and limits in `settings`.
    Runs until Ctrl+C, SIGTERM or the supervisor going away.
    """
    stop = stop_signal()
    telemetry = Telemetry(bus)
    settings = LiveSettings(initial_settings(args))
    link = Link(settings, stop) if args.supervised else None
    limiter = Limiter(0)
    # Appended to, so a restart from the dashboard doesn't wipe it.
    log = args.log.open("a", newline="") if args.log else None
    writer = csv.writer(log) if log else None
    if log and writer:
        if not log.tell():
            writer.writerow(log_header(list(bus.motors)))
        print(f"Logging to {args.log}")
    print("Running." if link else "Running, Ctrl+C to stop.")
    previous = time.perf_counter() - 1 / args.fps
    printed = 0.0
    try:
        while not stop.is_set():
            start = time.perf_counter()
            dt, previous = start - previous, start
            current = settings.current
            limiter.max_usage = current.load_limit / 100
            limiter.per_joint = (
                {}
                if current.grip_limit is None
                else {GRIPPER: current.grip_limit / 100}
            )
            limiter.stall_time = current.stall_time
            position, target = read()
            goal = send(limiter.limit(position, target, telemetry.joints, dt))
            snapshot = telemetry.poll(position, target, goal, limiter.holds)
            snapshot["settings"] = current.to_dict()
            if link:
                snapshot["pose"] = viewer.pose(snapshot["joints"])
                link.send(snapshot)
            elif start - printed >= PRINT_INTERVAL:
                printed = start
                print(f"\r{status_line(snapshot)}", end="", flush=True)
            if writer:
                writer.writerow(log_row(snapshot))
            precise_sleep(1 / current.fps - (time.perf_counter() - start))
    finally:
        print("Stopping." if link else "\nStopping.")
        if log:
            log.close()


def teleop(args: argparse.Namespace) -> None:
    follower_port, leader_port = resolve_ports()
    robot = SO100Follower(SO100FollowerConfig(port=follower_port, id=FOLLOWER_ID))
    leader = SO100Leader(SO100LeaderConfig(port=leader_port, id=LEADER_ID))
    connect(robot)
    try:
        connect(leader)
    except BaseException:
        robot.disconnect()
        raise
    try:
        with overshoot(robot.bus, args.grip_overshoot / 100):
            control_loop(
                robot.bus,
                lambda: (robot.get_observation(), leader.get_action()),
                robot.send_action,
                args,
            )
    finally:
        leader.disconnect()
        robot.disconnect()


def demo(args: argparse.Namespace) -> None:
    bus = DemoBus()
    control_loop(bus, bus.read, bus.send, args)


def rerun_address(given: str | None, env: Mapping[str, str]) -> str | None:
    """Where the sim streams to: the flag, then $RERUN_ADDRESS, then the project's
    rerun service when exo set its port for this task; None spawns a window."""
    if given:
        return given
    if env.get("RERUN_ADDRESS"):
        return env["RERUN_ADDRESS"]
    if env.get("GRPC_PORT"):
        return f"rerun+http://127.0.0.1:{env['GRPC_PORT']}/proxy"
    return None


def sim(args: argparse.Namespace) -> None:
    from robot.arm.sim import SimBus  # newton takes a moment to import

    viewer = None
    if not args.no_rerun:
        import newton

        address = rerun_address(args.rerun, os.environ)
        viewer = newton.viewer.ViewerRerun(
            address=address,
            serve_web_viewer=False,
            record_to_rrd=str(args.rrd) if args.rrd else None,
        )
        print(f"Rerun: {address or 'viewer window'}")
    bus = SimBus(payload=args.payload, viewer=viewer, solver=args.solver)
    print(f"Physics: {args.solver} on {bus.device}")
    try:
        control_loop(bus, bus.read, bus.send, args)
    finally:
        if viewer:
            viewer.close()


def cad(argv: list[str]) -> None:
    """Compile the arm spec to a SolidCraft command script."""
    from robot.arm import cad, spec

    path = Path(argv[0]) if argv else Path("build/arm.json")
    expect = cad.write(spec.load(), path)
    print(f"{path}: {expect['bodies']} bodies, {expect['volume_mm3']:.0f} mm³ expected")


def run(command: str, argv: list[str]) -> None:
    """Run the loop here without a dashboard, else under a supervisor."""
    args = loop_args(command, argv)
    if args.supervised or args.no_dashboard:
        {"teleop": teleop, "demo": demo, "sim": sim}[command](args)
        return
    if command == "teleop":
        resolve_ports()  # here, so first-time setup can prompt in the terminal
    child = [sys.executable, "-m", "robot.main", command, *argv]
    # The 3D view is the SO-100; the simulated arm is drawn by rerun instead.
    files = {} if args.no_viewer or command == "sim" else viewer_files()
    try:
        supervisor = Supervisor(
            [*child, "--supervised"],
            LiveSettings(initial_settings(args)),
            args.port,
            files,
        )
    except OSError as error:
        sys.exit(
            f"Can't serve the dashboard on port {args.port} ({error}). "
            "Is another `uv run main` still running?"
        )
    supervisor.run()


def main() -> None:
    argv = sys.argv[1:]
    command = argv.pop(0) if argv and not argv[0].startswith("-") else "teleop"
    commands: dict[str, Callable[[list[str]], None]] = {
        "setup": lambda _: setup(),
        "calibrate": lambda _: calibrate(),
        "teleop": lambda argv: run("teleop", argv),
        "demo": lambda argv: run("demo", argv),
        "sim": lambda argv: run("sim", argv),
        "cad": cad,
    }
    if command not in commands:
        sys.exit(__doc__)
    commands[command](argv)


if __name__ == "__main__":
    main()
