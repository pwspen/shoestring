# robot

Teleoperate an SO-100 follower arm from an SO-100 leader arm with [LeRobot](https://github.com/huggingface/lerobot).

```bash
uv run main setup      # once: unplug the leader when asked, ports are saved to ports.json
uv run main calibrate  # once per arm
uv run main            # teleoperate (Ctrl+C to stop), --fps N to change the loop rate
uv run main demo       # dashboard with a fake arm, no hardware needed
uv run main sim        # dashboard on the next arm, simulated in Newton, viewed in rerun
uv run main cad        # compile the next arm's spec to a SolidCraft script
```

While teleoperating, a dashboard runs at http://127.0.0.1:8000/: a live 3D view of
the follower (see [viewer.md](src/robot/dashboard/viewer.md)) and the load on each joint (see
[dashboard.md](src/robot/dashboard/dashboard.md)).
Its buttons stop, start and restart the control loop, which runs as a child
process so a restart loads the latest code (see [supervisor.md](src/robot/supervisor.md)).

Arms are identified by USB serial number, so replugging or swapping ports is fine.
`ports.json` is machine-specific and not committed. Teleop runs its own loop
on lerobot's SO-100 classes (same calibration files as `lerobot-teleoperate`) so it
can also read servo load and health, see [telemetry.md](src/robot/control/telemetry.md).
It also keeps each follower joint under `--load-limit` % (default 95) of its torque
limit so the servos' overload protection doesn't trip, see [limiter.md](src/robot/control/limiter.md).
The follower gripper can close past its calibrated end so it actually grips, with
`--grip-limit` setting the force, see [gripper.md](src/robot/control/gripper.md).

All code is the `robot` package in [src/robot/](src/robot/README.md); no `.py` files
at the root. `uv run main` is its `main` script (`[project.scripts]` in `pyproject.toml`).
Tests mirror the package under [tests/](tests/README.md), never next to the code:
`uv run python -m unittest discover -s tests -p '*_test.py'`.

Design notes for the next, force-controlled 6-DOF arm live in [hardware/](hardware/README.md);
its numbers and simulator in [src/robot/arm/](src/robot/arm/README.md). The sim streams
to a rerun server, `--rerun ADDRESS`; `mise run rerun` is that server, which exo also
runs as the project's service (`exo.json`), see [rerun.md](src/robot/arm/rerun.md).
