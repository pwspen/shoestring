"""Teleoperate an SO-100 follower arm from an SO-100 leader arm, or run the same
loop on a simulated robot.

Usage:
    uv run main setup      # detect which USB port is leader / follower
    uv run main calibrate-desk  # record leader desk touches for sim --cartesian
    uv run main calibrate-workspace  # teach six reference poses after calibrate-desk
    uv run main calibrate  # calibrate both arms (once)
    uv run main            # teleoperate, with the dashboard on the service's page
    uv run main sim        # drive the three-finger arm with an SO-101
    uv run main sim --robot so100  # simulate the SO-100
    uv run main sim --showcase  # repeat the README motion without USB
    uv run main sim --robot arm --no-leader  # automatic sweep without USB
    uv run main demo       # alias of sim
    uv run main cad [FILE] # Trio assembly for SolidCraft (build/arm.glb)
                           # ROBOT_SPLIT=1 or 0 keeps the legacy scripts and --no-build
    uv run main cad --rear # rear servo packaging study, no cut order (build/rear.json)
    uv run main rerun      # the service: the rerun server runs stream to, and the dashboard
With the dashboard, the loop runs in a child process it can stop and restart.
Options for teleop / sim: --robot so100|arm, --fps N (60 for teleop, 50 for sim),
    --port N, --no-dashboard, --log FILE.csv, --load-limit PCT (0 disables),
    --grip-limit PCT, --rerun ADDRESS | --no-rerun, --rrd FILE (see viewer.md);
    teleop only: --grip-overshoot PCT;
    sim only: --payload KG, --solver featherstone|kamino|lox|kinematic,
    --leader | --no-leader, --cartesian | --workspace, --record-leader FILE | --replay-leader FILE, --leader-port DEVICE, --leader-id ID (see robots/leader.md)
"""

import argparse
import csv
import math
import sys
import time
from collections.abc import Callable
from contextlib import ExitStack
from pathlib import Path
from typing import Any

from lerobot.utils.robot_utils import precise_sleep

from robot import robots
from robot.control.limiter import Limiter
from robot.control.settings import LiveSettings, Settings
from robot.control.telemetry import Bus, Telemetry, log_header, log_row, status_line
from robot.readouts import Readouts
from robot.robots import desk, manual
from robot.robots.leader import LeaderTargets, leader_port, so101_targets
from robot.robots.robot import Read, Send
from robot.robots.so100 import calibrate, setup
from robot.service import serve
from robot.supervisor import PRINT_INTERVAL, Link, Supervisor, stop_signal
from robot.viewer import Pose, open_viewer

Show = Callable[[dict[str, Any]], None]


def leader_options(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--leader-port",
        metavar="DEVICE",
        help="use this SO-101 USB port instead of ports.json",
    )
    parser.add_argument(
        "--leader-id",
        metavar="ID",
        help="LeRobot calibration ID (default leader)",
    )


def calibrate_desk(argv: list[str], *, workspace: bool = False) -> None:
    from robot.robots import workspace_profile

    command = "calibrate-workspace" if workspace else "calibrate-desk"
    parser = argparse.ArgumentParser(
        prog=f"main {command}",
        description="Record six reference poses for sim --robot arm --workspace."
        if workspace
        else "Record 12 SO-101 desk touches for sim --robot arm --cartesian.",
    )
    leader_options(parser)
    args = parser.parse_args(argv)
    with so101_targets(robots.load("arm"), args.leader_port, args.leader_id) as source:
        try:
            assert source.leader is not None
            module = workspace_profile if workspace else desk
            module.calibrate(source.leader.calibration_fpath, source.read_pose)
        except (KeyboardInterrupt, EOFError):
            sys.exit("Calibration cancelled.")


def loop_args(command: str, argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(prog=f"main {command}")
    parser.add_argument(
        "--robot",
        choices=robots.NAMES,
        default="arm" if command == "sim" else "so100",
        help="which robot to run (sim defaults to arm, teleop to so100)",
    )
    # The sim's physics steps at 2 ms, ten per cycle at 50 Hz.
    parser.add_argument(
        "--fps",
        type=int,
        default=60 if command == "teleop" else 50,
        help="control loop rate",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=8000,
        help="port of the run's control API, which the dashboard relays",
    )
    parser.add_argument("--no-dashboard", action="store_true")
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
        help="teleop: let the follower gripper close this %% of its range past calibration",
    )
    parser.add_argument(
        "--rerun",
        metavar="ADDRESS",
        help="stream to this rerun server (rerun+http://HOST:PORT/proxy); "
        "default $RERUN_ADDRESS, else the rerun service",
    )
    parser.add_argument("--no-rerun", action="store_true", help="don't draw the run")
    parser.add_argument("--rrd", type=Path, help="also record the rerun stream here")
    parser.add_argument(
        "--payload", type=float, default=0.0, help="sim: kg held at the fingertips"
    )
    parser.add_argument(
        "--solver",
        choices=["featherstone", "kamino", "lox", "kinematic"],
        default=None,
        help="sim: the robot's own unless given. lox (the arm's default) runs its "
        "closed rod loops in real time on a GPU; kamino solves them exactly but "
        "far slower; kinematic poses the joints at their goals without dynamics",
    )
    if command == "sim":
        parser.add_argument(
            "--balance-mm",
            type=float,
            nargs=2,
            metavar=("LIFT", "CRANK"),
            help="Standard only (ROBOT_SPLIT=0), set spring guides in mm above "
            "the shoulder. The split arm has fixed posts.",
        )
        source = parser.add_mutually_exclusive_group()
        source.add_argument(
            "--leader",
            action="store_true",
            default=None,
            help="drive the simulation with the SO-101 leader (default for arm)",
        )
        source.add_argument(
            "--no-leader",
            dest="leader",
            action="store_false",
            help="run the automatic sweep without USB hardware",
        )
        parser.add_argument(
            "--showcase",
            action="store_true",
            help="repeat the split arm's README motion without USB (defaults to kinematic)",
        )
        leader_options(parser)
        parser.add_argument(
            "--wrist",
            choices=("direct", "orientation"),
            help="SO-101 wrist mapping (default orientation)",
        )
        motion = parser.add_mutually_exclusive_group()
        motion.add_argument(
            "--record-leader",
            type=Path,
            metavar="FILE",
            help="record calibrated leader samples to a new file",
        )
        motion.add_argument(
            "--replay-leader",
            type=Path,
            metavar="FILE",
            help="use recorded samples without USB and hold the last pose",
        )
        mapping = parser.add_mutually_exclusive_group()
        mapping.add_argument(
            "--workspace",
            action="store_true",
            help="use calibrated workspace references (run calibrate-workspace first)",
        )
        mapping.add_argument(
            "--cartesian",
            action="store_true",
            help="map SO-101 motion relative to the desk (implies --leader, run calibrate-desk first)",
        )
        parser.add_argument(
            "--play",
            nargs="?",
            const="touch",
            choices=["touch", "hold"],
            help="add the playground: block towers and a ball to knock "
            "about and targets to touch with the fingertip (hold: stay at each a second)",
        )
    # Set by the supervisor on the child it runs.
    parser.add_argument("--supervised", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if command == "sim":
        if args.balance_mm and (
            args.robot != "arm" or not all(map(math.isfinite, args.balance_mm))
        ):
            parser.error("--balance-mm requires sim --robot arm and two finite heights")
        if args.replay_leader and args.leader_port:
            parser.error("--replay-leader conflicts with --leader-port")
        if (
            args.record_leader
            or args.replay_leader
            or args.wrist
            or args.workspace
            or args.cartesian
            or args.leader_port is not None
            or args.leader_id is not None
        ):
            if args.leader is False:
                parser.error(
                    "--no-leader conflicts with leader input and mapping options"
                )
            args.leader = True
        if (args.cartesian or args.workspace) and args.robot != "arm":
            parser.error("--cartesian and --workspace require sim --robot arm")
        args.wrist = args.wrist or "orientation"
        supports_leader = args.robot == "arm"
        if args.showcase:
            if not supports_leader or args.leader:
                parser.error("--showcase requires sim --robot arm without leader input")
            args.leader = False
            args.solver = args.solver or "kinematic"
        if args.leader is None:
            args.leader = supports_leader
        if args.leader and not supports_leader:
            parser.error("SO-101 input requires sim --robot arm")
    return args


def initial_settings(args: argparse.Namespace) -> Settings:
    leader_arm = None
    if args.robot == "arm" and hasattr(args, "play"):
        leader_arm = bool(args.play or args.showcase)
    return Settings(
        args.fps,
        args.load_limit,
        args.grip_limit,
        args.stall_time,
        leader_arm=leader_arm,
        zone_metric="materials"
        if leader_arm is not None and not args.no_rerun
        else None,
    )


def control_loop(
    bus: Bus,
    read: Read,
    send: Send,
    args: argparse.Namespace,
    show: Show | None = None,
    configure_overlays: Callable[[Settings], None] | None = None,
) -> None:
    """Each cycle: `read` position and leader target, limit, `send` the goal.

    `send` returns the goal actually sent. `show` gets every snapshot to draw.
    Supervised, every cycle's telemetry goes to the supervisor, which can change
    rate and limits in `settings`. Runs until Ctrl+C, SIGTERM or the supervisor
    going away.
    """
    stop = stop_signal()
    telemetry = Telemetry(bus)
    settings = LiveSettings(initial_settings(args))
    targets = getattr(bus, "targets", None)
    leader = targets if isinstance(targets, LeaderTargets) else None
    link = (
        Link(settings, stop, leader.manual if leader else None)
        if args.supervised
        else None
    )
    grip_joints = robots.load(args.robot).grip_joints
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
                else dict.fromkeys(grip_joints, current.grip_limit / 100)
            )
            limiter.stall_time = current.stall_time
            if configure_overlays:
                configure_overlays(current)
            position, target = read()
            goal = send(limiter.limit(position, target, telemetry.joints, dt))
            snapshot = telemetry.poll(position, target, goal, limiter.holds)
            if leader:
                snapshot["manual"] = leader.trims
                snapshot["bouncing"] = leader.manual.bouncing
                snapshot["hand_demo"] = leader.manual.demo_phase
                snapshot["ranges"] = leader.manual.ranges
            snapshot["settings"] = current.to_dict()
            if legend := getattr(bus, "zone_legend", None):
                snapshot["zone_legend"] = legend
            if show:
                show(snapshot)
            if link:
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
    robot = robots.load(args.robot)
    if robot.live is None:
        sys.exit(
            f"The {robot.name} has no live driver yet; "
            f"try `uv run main sim --robot {robot.name}`."
        )
    viewer = open_viewer(args)
    show: Show | None = None
    configure_overlays = None
    if viewer:
        pose, readouts = Pose(robot, viewer), Readouts()

        configure_overlays = pose.overlays.configure

        def both(snapshot: dict[str, Any]) -> None:
            pose.show(snapshot)  # first: it sets the frame's time
            readouts.show(snapshot)

        show = both

    try:
        with robot.live(args) as (bus, read, send):
            control_loop(bus, read, send, args, show, configure_overlays)
    finally:
        if viewer:
            viewer.close()


def leader_error(error: BaseException, robot: str) -> SystemExit:
    return SystemExit(
        f"{error}\nFor an automatic sweep without USB, run "
        f"'uv run main sim --robot {robot} --no-leader'."
    )


def sim(args: argparse.Namespace) -> None:
    from robot.play.playground import Playground  # newton takes a moment to import
    from robot.sim import SimBus

    robot = robots.load(args.robot)
    if args.play and robot.play is None:
        sys.exit(f"The {robot.name} has no playground yet; try --robot arm.")
    with ExitStack() as stack:
        targets = None
        if args.leader:
            source = so101_targets(
                robot,
                args.leader_port,
                args.leader_id,
                cartesian=args.cartesian,
                workspace=args.workspace,
                record=args.record_leader,
                replay=args.replay_leader,
                wrist=args.wrist,
            )
            try:
                targets = stack.enter_context(source)
            except (SystemExit, OSError, RuntimeError) as error:
                raise leader_error(error, robot.name) from error
        options: dict[str, Any] = {"targets": targets}
        if args.balance_mm:
            options["balance_mm"] = args.balance_mm
        if args.showcase:
            from robot.robots.arm import ARM
            from robot.showcase.motion import LEADER, LEADER_PAN_LIMIT, Routine

            if not ARM.split.enabled:
                sys.exit("The showcase requires the split arm. Unset ROBOT_SPLIT.")
            options.update(
                targets=Routine({j.name: j.range for j in robot.joints}),
                twin_base=LEADER,
                twin_pan_limit=LEADER_PAN_LIMIT,
            )
        viewer = open_viewer(args)
        try:
            simulate = robot.sim or SimBus
            solver = args.solver or robot.solver
            bus = simulate(
                robot,
                payload=args.payload,
                **options,
                viewer=viewer,
                solver=solver,
                play=Playground(robot, args.play == "hold", leader=targets)
                if args.play
                else None,
            )
            steps = "" if bus.kinematic else f", {bus.dt * 1000:g} ms steps"
            print(f"Physics: {solver} on {bus.device}{steps}")
            # The bus draws each frame as it reads, so the readouts share its time.
            show = Readouts().show if viewer else None
            if targets and not args.supervised:
                stack.enter_context(
                    manual.terminal(lambda key: targets.manual.update(key, pulse=True))
                )
            control_loop(
                bus,
                bus.read,
                bus.send,
                args,
                show,
                configure_overlays=bus.configure_overlays,
            )
        finally:
            if viewer:
                viewer.close()


def build_design(path: Path, expect: dict, tolerance: float, *, skip: bool) -> None:
    """Build the script with solidcraft-cli where it is installed and the
    person hasn't said `--no-build`, and compare the result with `expect`;
    otherwise say how to run it by hand."""
    from robot.arm import cad

    design = path.with_suffix(".sc")
    try:
        found = None if skip else cad.build(path, expect, tolerance)
    except cad.BuildError as error:
        sys.exit(str(error))
    if found is None:
        print(
            f"run it with `{cad.CLI} run {path}`, then open {design};"
            " it also exports the printed parts under prints/"
        )
        return
    print(
        f"{design}: built, {found['bodies']} bodies and {found['volume_mm3']:.0f} mm³"
        f" as expected (within {tolerance:.1%}); printed parts under prints/"
    )


def cad(argv: list[str]) -> None:
    """Export the main fit assembly or compile a legacy SolidCraft script."""
    from robot.arm import cad, clearance, cut_jig, fasteners, spec

    if argv == ["--rear"]:
        from robot.arm import rear

        rear.write(spec.load(), Path("build/rear.json"))
        return
    skip = "--no-build" in argv
    argv = [a for a in argv if a != "--no-build"]
    arm = spec.active()
    default = "build/arm.glb" if arm.integrated else "build/arm.json"
    path = Path(argv[0]) if argv else Path(default)
    if arm.integrated:
        from robot.arm import integrated

        integrated.export(arm, path)
        return
    tolerance = arm.arm.cad_tolerance
    if arm.split.enabled:
        from robot.arm.split import report

        expect = report.generate(arm, path)
        build_design(path, expect, tolerance, skip=skip)
        return

    gaps = (
        clearance.sweep(arm)
        | clearance.balance_gaps(arm)
        | clearance.folded_gaps(arm)
        | clearance.roll_balance_gaps(arm)
    )
    for pair, gap in sorted(gaps.items(), key=lambda item: item[1]):
        print(f"{pair}: {gap:.2f} mm sampled gap")
    if min(gaps.values()) <= 0:
        sys.exit("Arm clearance check failed. Review the indicated envelopes.")
    print(
        "Sampled envelopes only. HOLD fabrication pending hardware/balance.md and hardware/elbow.md checks."
    )
    pose = clearance.vertical_grasp(arm)
    print(
        f"Mounted, vertical closed grip at base height: radius {pose.radius * 1000:.1f} mm "
        f"at lift {pose.lift:.2f}°, fold {pose.fold:.2f}°, pitch {pose.pitch:.2f}°. "
        "Geometry only. Hold fabrication pending hardware/roll.md checks."
    )
    if arm.bank.enabled:
        from robot.arm.bank import report

        print(f"{report.generate(path.parent / 'forearm', arm)}: forearm fit checks")
        print(
            "Bank included at mid stroke. HOLD fabrication pending tube, drive and routing checks."
        )
    if arm.bank.enabled and arm.bank.count == 6:
        study = path.with_name(
            "tripod.json" if path.name != "tripod.json" else "tripod-study.json"
        )
        expect = cad.write(arm, study, three_finger=True)
        shopping = path.parent / "fasteners.md"
        shopping.write_text(fasteners.report(arm))
        print(
            f"{shopping}: kit targets and unresolved hardware for the three-finger arm"
        )
        print(
            f"{study}: six-line wrist and split-pad jointed hand. Fit study only, separate from claw clearances and purchase quantities."
        )
        build_design(study, expect, tolerance, skip=skip)
    if arm.inner_drive:
        from robot.arm import roll_check

        roll_check.write(arm, path.parent)
        print(f"{path.parent / 'roll.md'} and HOLD_roll prints — cartridge fit checks")
    expect = cad.write(arm, path)
    print(f"{path}: {expect['bodies']} bodies, {expect['volume_mm3']:.0f} mm³ expected")
    build_design(path, expect, tolerance, skip=skip)
    print(f"{cut_jig.write(arm, path.parent)}: tube length gauges, ready to slice")
    dxfs = cad.write_sheets(arm, path.parent / "sheet")
    print(f"{path.parent / 'sheet'}: {len(dxfs)} DXFs for SendCutSend")
    bom = path.parent / "bom.md"
    bom.write_text(cad.bom(arm))
    print(f"{bom}: bill of materials")


def run(command: str, argv: list[str]) -> None:
    """Run the loop here without a dashboard, else under a supervisor."""
    args = loop_args(command, argv)
    if (
        command == "sim"
        and args.leader
        and not args.supervised
        and not args.replay_leader
    ):
        # Prompt before terminal controls take over. Keep argv unchanged so
        # each dashboard restart looks up the saved serial on its current port.
        try:
            args.leader_port = leader_port(args.leader_port, discover=True)
        except (SystemExit, OSError) as error:
            raise leader_error(error, args.robot) from error
    if args.supervised or args.no_dashboard:
        {"teleop": teleop, "sim": sim}[command](args)
        return
    if command == "teleop" and (prepare := robots.load(args.robot).prepare):
        prepare()  # here, so first-time setup can prompt in the terminal
    child = [sys.executable, "-m", "robot.main", command, *argv]
    try:
        supervisor = Supervisor(
            [*child, "--supervised"],
            LiveSettings(initial_settings(args)),
            args.port,
        )
    except OSError as error:
        sys.exit(
            f"Can't serve the dashboard on port {args.port} ({error}). "
            "Is another `uv run main` still running?"
        )
    with ExitStack() as stack:
        if command == "sim" and args.leader:
            stack.enter_context(manual.terminal(supervisor.press))
        supervisor.run()


def main() -> None:
    argv = sys.argv[1:]
    command = argv.pop(0) if argv and not argv[0].startswith("-") else "teleop"
    commands: dict[str, Callable[[list[str]], None]] = {
        "setup": lambda _: setup(),
        "calibrate-desk": calibrate_desk,
        "calibrate-workspace": lambda argv: calibrate_desk(argv, workspace=True),
        "calibrate": lambda _: calibrate(),
        "teleop": lambda argv: run("teleop", argv),
        "sim": lambda argv: run("sim", argv),
        "demo": lambda argv: run("sim", argv),
        "cad": cad,
        "rerun": lambda _: serve(),
    }
    if command not in commands:
        sys.exit(__doc__)
    commands[command](argv)


if __name__ == "__main__":
    main()
