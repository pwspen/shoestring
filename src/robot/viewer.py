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
from collections.abc import Mapping
from pathlib import Path
from typing import TYPE_CHECKING, Any

from robot.readouts import blueprint
from robot.robots.robot import Robot
from robot.service import Service, running, state_file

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
    None spawns a window."""
    if given:
        return given
    if env.get("RERUN_ADDRESS"):
        return env["RERUN_ADDRESS"]
    if env.get("GRPC_PORT"):
        return f"rerun+http://127.0.0.1:{env['GRPC_PORT']}/proxy"
    return service["address"] if service else None


def open_viewer(args: argparse.Namespace) -> "newton.viewer.ViewerRerun | None":
    """A rerun viewer per the --rerun, --rrd and --no-rerun flags, or None."""
    if args.no_rerun:
        return None
    os.environ.setdefault("RERUN_FLUSH_TICK_SECS", FLUSH_TICK)
    import newton  # takes a moment, so only when it's used

    service = running()
    address = rerun_address(args.rerun, os.environ, service)
    viewer = newton.viewer.ViewerRerun(
        address=address,
        serve_web_viewer=False,
        record_to_rrd=str(args.rrd) if args.rrd else None,
    )
    poses_only(viewer)
    # Newton sends its own layout again on the first scalar; make it ours.
    viewer._get_blueprint = blueprint
    import rerun as rr

    rr.send_blueprint(blueprint())
    if service and address == service["address"] and not args.rrd:
        follow_service(viewer, state_file("rerun"))
    print(f"Rerun: {address or 'viewer window'}")
    return viewer


def follow_service(viewer: Any, path: Path, every: float = CHECK_SERVICE) -> None:
    """Keep `viewer` drawing to the service across its restarts.

    rerun's SDK never reconnects once its stream drops, and a new server has
    none of what was logged once, the meshes and the layout. So every `every`
    seconds the first thing a frame does is look whether the service has
    advertised itself anew (`path` rewritten). If so, a thread reconnects, as
    replacing a dead stream can block for seconds, and the next frame after
    that logs the model again.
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
            # Newton logs a mesh it has seen before as static, which the
            # Clear that hides each reference mesh can't hide: every part
            # would also show at its origin. Forget them all first.
            viewer._meshes, viewer._instances = {}, {}
            viewer.set_model(viewer.model)  # logs every mesh again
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


def poses_only(viewer: Any) -> None:
    """Make `viewer` log each body's mesh once and only its pose after that.

    Newton's `log_state` passes the shape colors every frame, which its rerun
    viewer takes for an appearance change and answers by logging every mesh
    again: 1.1 MB a frame for the SO-100, more than the stream can carry at 60
    fps, so the SDK blocked and the page lagged by minutes. Colors here never
    change after the first frame.
    """
    log_instances = viewer.log_instances

    def log(
        name: str,
        mesh: str,
        xforms: Any,
        scales: Any,
        colors: Any,
        materials: Any,
        hidden: bool = False,
        opacities: Any = None,
    ) -> None:
        if viewer._qualify(name) in viewer._instances:
            colors = opacities = None
        log_instances(name, mesh, xforms, scales, colors, materials, hidden, opacities)

    viewer.log_instances = log


class Pose:
    """A live robot drawn from each snapshot: the model posed from the reported
    joint angles, with each joint's load as a scalar."""

    def __init__(self, robot: Robot, viewer: "newton.viewer.ViewerBase") -> None:
        import newton

        self.robot, self.viewer = robot, viewer
        self.model = robot.model(0.0, False, "cpu")
        self.state = self.model.state()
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
        self.viewer.begin_frame(float(snapshot["t"]))
        self.viewer.log_state(self.state)
        for name, data in joints.items():
            if data.get("load") is not None:
                self.viewer.log_scalar(f"load/{name}", float(data["load"]))
        self.viewer.end_frame()
