[![The simulated split arm reaches toward the camera and flexes its three fingers beside an SO-101 leader](media/showcase.webp)](media/showcase.mp4?raw=true)

# robot

Teleoperate an SO-100 follower arm from an SO-100 leader arm with [LeRobot](https://github.com/huggingface/lerobot).
[Full demo (1080p MP4)](media/showcase.mp4?raw=true) · [Video guide](src/robot/showcase/video.md) · [Licenses](LICENSE.md)

```bash
uv run main setup      # once: unplug the leader when asked, ports are saved to ports.json
uv run main calibrate  # once per arm
uv run main            # teleoperate (Ctrl+C to stop), --fps N to change the loop rate
uv run main sim        # Arm with ribbed TPU hand in Newton with Lox and an SO-101 leader (alias: demo)
uv run main sim --no-leader  # automatic sweep without USB
uv run main sim --robot so100  # simulate the SO-100 follower
uv run main sim --robot arm --play  # … in a playground: blocks to knock off a table,
                       # targets to touch (`--play hold`: hold still at each), and
                       # an SO-101 twin for scale and a reach line under each arm
                       # (--solver lox|kamino|kinematic: real-time, exact or no physics)
uv run main cad        # editable SolidCraft assembly in build/arm.json
                       # HOLD fabrication and powered use, see hardware/trio.md
uv run main cad build/arm.glb  # single-file preview
```

Live or simulated, every run is drawn in [rerun](https://rerun.io): the robot's bodies and each joint's load, torque or deflection, see [viewer.md](src/robot/viewer.md).
The service homepage (`mise run rerun`, http://127.0.0.1:9090/ by hand) links to mass and inertia, the bill of materials, a [MaixSense A010 depth camera](src/robot/depth/a010.md)'s
feed at `/depth` and the [live dashboard](src/robot/dashboard/dashboard.md) at `/dashboard`, that view beside the run's controls.
Its buttons stop, start and restart the control loop, which runs as a child process so a restart loads the latest code (see [supervisor.md](src/robot/supervisor.md)).
Both modes share one description per robot, see [robots/](src/robot/robots/README.md).
The simulated arm's playground and its games are described in [play.md](src/robot/play/play.md).

For [SO-101 input to the simulator](src/robot/robots/leader.md), only the leader is needed.
Arms are identified by USB serial number, so replugging or swapping ports is fine.
`ports.json` is machine-specific and not committed. Teleop runs its own loop on lerobot's SO-100 classes (same calibration files as `lerobot-teleoperate`) so it can also read servo load and health, see [telemetry.md](src/robot/control/telemetry.md).
It also keeps each follower joint under `--load-limit` % (default 95) of its torque limit so the servos' overload protection doesn't trip, see [limiter.md](src/robot/control/limiter.md).
The follower gripper can close past its calibrated end so it actually grips, with `--grip-limit` setting the force, see [gripper.md](src/robot/control/gripper.md).

All code is the `robot` package in [src/robot/](src/robot/README.md); no `.py` files at the root. `uv run main` is its `main` script (`[project.scripts]` in `pyproject.toml`).
Tests mirror the package under [tests/](tests/README.md), never next to the code. `uv run python -m unittest discover -s tests -p '*_test.py'`.

[Explore part mass and inertia](src/robot/dashboard/parts.html) offline or from the dashboard.

The [arm benchmark against reBot B601](BENCHMARK.md) compares moving mass, inertia, spring balance and payload torque. **Commit staged changes with
`mise run commit -- -m "…"`** to refresh the tables before Exo runs its managed checks. The tests reject stale figures.
In a standalone clone run `mise run install-benchmark-hook` once, or add `mise run benchmark-staged` to an existing pre-commit hook.
Use `mise run benchmark` to preview the working tree figures.

See [hardware/](hardware/README.md) for the force-controlled 6-DOF arm's design and [src/robot/arm/](src/robot/arm/README.md) for its numbers and Newton model.
Runs stream to the local Exo rerun service by default. Use `--rerun ADDRESS` to send them elsewhere.

## Printed Trio arm · [Itemized BOM](hardware/bom.md)

| Subsystem | Estimated USD |
|---|---:|
| Primary motors, drivers and encoders | $426 |
| Wrist and hand | $162 |
| Structure and transmissions | $146 |
| Proposed gravity spring retrofit | $90 |
| Power and electronics | $105 |
| Vision | $100 |
| **One arm** | **$1,029** |
