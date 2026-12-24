# control

The arm side of teleop: reading servo telemetry, the load limiter, the gripper
overshoot, and the live settings the loop reads each step. `main.py` in `robot/`
wires these into the control loop, over a live bus or `sim.py`'s.

- Never imports from `dashboard/`, so the loop can run without the web side.
- Tests live in `tests/control/`, see [tests/README.md](../../../tests/README.md).

The [pendulum study](pendulum.md) supplies offline validation for the dashboard. Keep the simulated controller separate from hardware commands.

Topics: [telemetry.md](telemetry.md), [limiter.md](limiter.md),
[gripper.md](gripper.md), [settings.md](settings.md).
