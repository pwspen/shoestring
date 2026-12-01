# control

The arm side of teleop: reading servo telemetry, the load limiter, the gripper
overshoot, the live settings the loop reads each step, and a fake arm for the demo.
`main.py` in `robot/` wires these into the control loop.

- Never imports from `dashboard/`, so the loop can run without the web side.
- Tests live in `tests/control/`, see [tests/README.md](../../../tests/README.md).

Topics: [telemetry.md](telemetry.md), [limiter.md](limiter.md),
[gripper.md](gripper.md), [settings.md](settings.md).
