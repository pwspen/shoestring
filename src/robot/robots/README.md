# robots

One description per robot, shared by every mode: `uv run main teleop|sim
--robot NAME`. `robot.py` says what a description is (joints in dashboard
units, the actuator behind each, a Newton model, a live connection where the
hardware exists, a `SimBus` subclass for forces beyond the motors, where
`sim --play` puts its props); `__init__` loads one by name.

- `so100.py`: the SO-100 over lerobot. Its URDF and meshes are downloaded once
  into `~/.cache/robot/`; also `setup`, `calibrate`, the port lookup, and how
  an SO-100 copies the next arm's pose (`LIKE_ARM`, for the playground's twin).
- `arm.py`: the next arm, from [arm/](../arm/README.md)'s spec and model, plus
  its gravity springs and rod drive in the simulator. No live driver yet.

The [SO-101 leader](leader.md) supplies targets for the simulated arm independently
of the physical SO-100 pair.

Rules:

- A robot's numbers live here (or in its spec), never in `sim.py`, `main.py`
  or the dashboard; those only know joints, units and actuators.
- The live and simulated bus of one robot report the same joint names and
  units, so the control loop, limiter and dashboard can't tell them apart.
- Adding a robot means a module here, a name in `NAMES`, and tests under
  `tests/robots/`; nothing else should change.
