# arm

The next arm ([hardware/arm.md](../../../hardware/arm.md)) as code: its numbers,
a Newton rigid-body model of it, and a simulator that stands in for the
hardware behind the control loop (`uv run main sim`).

- `params.py`: every dimension, mass, motor limit and spring constant, with
  the joint chain. The one place such numbers live; docs and tools quote it.
- `model.py`: builds the `newton.Model` from the chain.
- `sim.py`: `SimBus`, the fake bus (same shape as `control/demo.py`'s) that
  steps Newton, models the motors, series springs, gravity balance and the
  rod parallelogram, and feeds a Newton viewer (rerun) when given one.

Rules:

- A number that describes the arm goes in `params.py`, marked `(est)` unless
  it is a datasheet or measured value; nothing else hard-codes one.
- Physics stays in Newton; what the actuators do to the joints is plain
  Python in `sim.py`, so experiments change a few lines, not a model file.
- Imports `robot.control` only for the bus interface; never `robot.dashboard`.
- Tests under `tests/arm/`; keep them to a few seconds of simulated time.
