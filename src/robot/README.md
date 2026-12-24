# robot

The teleop package. `main.py` holds the commands and the control loop; its `main()`
is the `uv run main` script. `supervisor.py` runs that loop as a child process
(`python -m robot.main … --supervised`) behind the dashboard, see
[supervisor.md](supervisor.md).

`sim.py` runs a robot's Newton model behind the same bus interface the hardware
has (`uv run main sim`); `viewer.py` draws live and simulated runs in rerun and
`service.py` is the project's service, the rerun server they find and
stream to plus the robot site, see [viewer.md](viewer.md);
`readouts.py` logs each servo's load and readings there, see [readouts.md](readouts.md).
`stream.py` packs what a run sends each frame, see [stream.md](stream.md). The rest is split into [robots/](robots/README.md), one
description per robot for both modes, [control/](control/README.md), the arm
side of the loop, [dashboard/](dashboard/README.md), the web interface,
[depth/](depth/README.md), the depth cameras it shows,
[arm/](arm/README.md), the next arm's spec and its CAD and Newton models, and
[play/](play/README.md), the sim's playground. The offline
[showcase](showcase/README.md) shares the simulator's motion and geometry.

The [XDrive updater](xdrive.md) runs locally on the Linux bench server. Only explicit, confirmed [pendulum deployments](dashboard/motor.md#double-pendulum) may invoke it from the dashboard.
`firmware_limits.py` reads the XDrive's limits from `firmware/rust/limits.toml`
and `protocol.py` its command fields from `firmware/rust/protocol.toml`, for
the dashboard and updater. `limits_audit.py` rejects restated numbers.

- Import with absolute `robot.` paths.
- No tests here; they mirror this tree under `tests/`.
- Machine files such as `ports.json` live at the repo root, not in the package.
