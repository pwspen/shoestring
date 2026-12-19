"""Where a run is drawn: rerun, through Newton's viewer, for the live arm and
the simulated one alike. See viewer.md for where the stream goes.

`open_viewer` makes the viewer from the command line, `Pose` draws a live
robot from the angles it reports (its model posed by forward kinematics, no
physics), and `SimBus` in sim.py draws itself.
"""

# Newton types its arrays Optional/float32; the calls here follow its examples.
# pyright: reportOptionalMemberAccess=false, reportArgumentType=false

import argparse
import os
import threading
import time
from collections.abc import Callable, Mapping
from pathlib import Path
from typing import TYPE_CHECKING, Any

from robot.overlays import ArmOverlays
from robot.readouts import blueprint
from robot.robots.robot import Robot
from robot.service import Service, running, state_file
from robot.stream import pack

if TYPE_CHECKING:
    import newton

# rerun's SDK batches log calls and flushes on a timer; its default of 200 ms
# arrives in visible chunks. The variable is read when the stream is made.
FLUSH_TICK = "0.008"
CHECK_SERVICE = 2.0  # s between looks for a restarted service


def rerun_address(
    given: str | None, env: Mapping[str, str], service: Service | None = None
) -> str | None:
    """Where to stream: the flag, then $RERUN_ADDRESS, then the project's rerun
    service when exo set its port for this task, then the running service;
    None when there's nowhere."""
    if given:
        return given
    if env.get("RERUN_ADDRESS"):
        return env["RERUN_ADDRESS"]
    if env.get("GRPC_PORT"):
        return f"rerun+http://127.0.0.1:{env['GRPC_PORT']}/proxy"
    return service["address"] if service else None


def open_viewer(args: argparse.Namespace) -> "newton.viewer.ViewerRerun | None":
    """A rerun viewer per the --rerun, --rrd and --no-rerun flags, or None.

    It never opens a window: the service's dashboard is the one place a run
    is shown, so with no server to stream to only --rrd records it."""
    if args.no_rerun:
        return None
    service = running()
    address = rerun_address(args.rerun, os.environ, service)
    if address is None and not args.rrd:
        print(
            "Not drawn: the rerun service isn't running (`mise run rerun`); "
            "--rrd FILE records the run instead."
        )
        return None
    os.environ.setdefault("RERUN_FLUSH_TICK_SECS", FLUSH_TICK)
    import newton  # takes a moment, so only when it's used
    import rerun as rr

    spawn = rr.spawn
    if address is None:
        # Newton spawns a window when given no address, which would also take
        # the stream from the file.
        rr.spawn = lambda **_: None
    try:
        viewer = newton.viewer.ViewerRerun(
            address=address,
            serve_web_viewer=False,
            record_to_rrd=str(args.rrd) if args.rrd and not address else None,
        )
    finally:
        rr.spawn = spawn
    if args.rrd and address:
        # Newton sets its file and gRPC sinks in succession. Rerun replaces
        # the first sink, so explicitly fan out before logging the first frame.
        rr.set_sinks(rr.FileSink(str(args.rrd)), rr.GrpcSink(address))
    viewer._get_blueprint = blueprint  # what a resend and a reconnect send
    resend = pack(viewer)
    rr.send_blueprint(blueprint())
    to_service = service is not None and address == service["address"]
    if to_service and not args.rrd:
        follow_service(viewer, state_file("rerun"), resend)
    if address and not to_service:
        print(f"Streaming to {address}")
    if args.rrd:
        print(f"Recording to {args.rrd}")
    return viewer


def follow_service(
    viewer: Any, path: Path, resend: Callable[[], None], every: float = CHECK_SERVICE
) -> None:
    """Keep `viewer` drawing to the service across its restarts.

    rerun's SDK never reconnects once its stream drops, and a new server has
    none of what was logged once, the meshes and the layout. So every `every`
    seconds the first thing a frame does is look whether the service has
    advertised itself anew (`path` rewritten). If so, a thread reconnects, as
    replacing a dead stream can block for seconds, and the next frame after
    that sends what was logged once again (`resend`).
    """
    import rerun as rr

    def stamp() -> int | None:
        try:
            return path.stat().st_mtime_ns
        except OSError:
            return None

    seen, checked = stamp(), time.monotonic()
    connected = threading.Event()
    begin_frame = viewer.begin_frame

    def connect(address: str) -> None:
        rr.connect_grpc(address, default_blueprint=viewer._get_blueprint())
        connected.set()

    def begin(t: float) -> None:
        nonlocal seen, checked
        if connected.is_set():
            connected.clear()
            resend()
        now = time.monotonic()
        if now - checked >= every:
            checked = now
            current = stamp()
            service = running(path) if current != seen else None
            if service:
                seen = current
                threading.Thread(
                    target=connect, args=(service["address"],), daemon=True
                ).start()
        begin_frame(t)

    viewer.begin_frame = begin


class Pose:
    """A live robot drawn from each snapshot: the model posed from the reported
    joint angles, with each joint's load as a scalar."""

    def __init__(self, robot: Robot, viewer: "newton.viewer.ViewerBase") -> None:
        import newton

        self.robot, self.viewer = robot, viewer
        self.model = robot.model(0.0, False, "cpu")
        self.state = self.model.state()
        self.overlays = ArmOverlays(robot.fingertips, self.model.body_label)
        self.q = self.model.joint_q.numpy().astype(float)
        self._eval_fk = newton.eval_fk
        viewer.set_model(self.model)

    def show(self, snapshot: Mapping[str, Any]) -> None:
        joints: Mapping[str, Mapping[str, Any]] = snapshot["joints"]
        for i, joint in enumerate(self.robot.joints):
            position = joints.get(joint.name, {}).get("position")
            if position is not None:
                self.q[i] = joint.to_angle(position)
        self.model.joint_q.assign(self.q)
        self._eval_fk(self.model, self.model.joint_q, self.model.joint_qd, self.state)
        t = float(snapshot["t"])
        self.viewer.begin_frame(t)
        self.viewer.log_state(self.state)
        for name, value in self.overlays.frame(t, self.state.body_q.numpy()).items():
            self.viewer.log_scalar(name, value)
        for joint in self.robot.joints:
            load = joints.get(joint.name, {}).get("load")
            if load is None:
                continue
            self.viewer.log_scalar(f"load/{joint.name}", float(load))
            actuator = joint.actuator
            if actuator.plot_load:
                # Present_Load is signed percent of peak, independent of the limiter.
                torque = abs(load) * actuator.peak / 100 / actuator.ratio
                self.viewer.log_scalar(f"motor_load/{joint.name}", torque)
        self.viewer.end_frame()
