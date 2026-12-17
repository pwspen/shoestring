# tools

Stand-alone scripts that explain or check parts of the hardware design in
[hardware/](../hardware/README.md). They are not part of the `robot` package
and nothing imports them.

- `gravity_balance.py`: interactive side view of the arm, its rod
  parallelogram and the two gravity-balance springs, with live torque
  readouts. `PORT=8765 uv run python tools/gravity_balance.py`, then open
  http://127.0.0.1:8765/.

Keep each launcher in one Python file using the standard library and the
shared [site renderer](../src/robot/dashboard/README.md). Derive design
numbers from the arm model and write no state.
