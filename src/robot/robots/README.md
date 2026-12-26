# robots

One description per robot, shared by every mode: `uv run main teleop|sim
--robot NAME`. `robot.py` says what a description is (joints in dashboard
units, the actuator behind each, a Newton model, fingertip and pan-axis
locations for [overlays](../viewer.md#overlays), a live connection where the
hardware exists, a `SimBus` subclass for forces beyond the motors, where
`sim --play` puts its props); `__init__` loads one by name.

- `so100.py` owns the SO-100 over LeRobot, setup, calibration and port lookup.
- `so101.py` shares the SO-101 geometry between the [leader](leader.md) and
  playground twin. Both SO models use `so_arm.py` to cache pinned URDFs and
  meshes in `~/.cache/robot/`.
- `arm.py`: the next arm, from [arm/](../arm/README.md)'s spec and model, plus
  the [turret motor controller](damping.md), lift assistance and coupled capstan drives
  in the simulator. Its [six-line wrist and hand](../../../hardware/bank.md#six-line-wrist-and-hand)
  use two equivalent wrist drives and either two Trio paddles or three legacy hand tendons. No live driver yet.

The [SO-101 leader](leader.md) supplies targets for the simulated arm independently
of the physical SO-100 pair. Keep [workspace calibration and replay](workspace.md)
separate from the follower solver. Leader geometry converts encoder angles to
handle measurements before the mapping uses them.

The [headless split-arm simulator](batch/runs.md) runs independent LOX worlds
without the live loop. Keep its Warp controller consistent with ArmSim.

Rules:

- A robot's numbers live here (or in its spec), never in `sim.py`, `main.py`
  or the dashboard; those only know joints, units and actuators.
- The live and simulated bus of one robot report the same joint names and
  units, so the control loop, limiter and dashboard can't tell them apart.
- Adding a robot means a module here, a name in `NAMES`, and tests under
  `tests/robots/`; nothing else should change.
