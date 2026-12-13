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
from collections.abc import Mapping
from typing import TYPE_CHECKING, Any

from robot.rerun_service import Service, running
from robot.robots.robot import Robot

if TYPE_CHECKING:
    import newton

# rerun's SDK batches log calls and flushes on a timer; its default of 200 ms
# arrives in visible chunks. The variable is read when the stream is made.
FLUSH_TICK = "0.008"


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


def rerun_page(
    args: argparse.Namespace, env: Mapping[str, str], service: Service | None
) -> str | None:
    """The web viewer the dashboard embeds: --rerun-page, then $RERUN_PAGE,
    then the running service's page when the run streams there."""
    if args.no_rerun:
        return None
    if given := args.rerun_page or env.get("RERUN_PAGE"):
        return given
    if service and rerun_address(args.rerun, env, service) == service["address"]:
        return service["page"]
    return None


def open_viewer(args: argparse.Namespace) -> "newton.viewer.ViewerRerun | None":
    """A rerun viewer per the --rerun, --rrd and --no-rerun flags, or None."""
    if args.no_rerun:
        return None
    os.environ.setdefault("RERUN_FLUSH_TICK_SECS", FLUSH_TICK)
    import newton  # takes a moment, so only when it's used

    address = rerun_address(args.rerun, os.environ, running())
    viewer = newton.viewer.ViewerRerun(
        address=address,
        serve_web_viewer=False,
        record_to_rrd=str(args.rrd) if args.rrd else None,
    )
    print(f"Rerun: {address or 'viewer window'}")
    return viewer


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
