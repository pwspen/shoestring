# tools

Stand-alone scripts that explain or check parts of the hardware design in
[hardware/](../hardware/README.md). They are not part of the `robot` package
and nothing imports them.

- `gravity_balance.py`: interactive side view of the arm, its rod
  parallelogram and the two gravity-balance springs, with live torque
  readouts. `PORT=8765 uv run python tools/gravity_balance.py`, then open
  http://127.0.0.1:8765/.

Rules: one file per tool, Python only, standard library plus
`robot.arm.spec`/`parts` for the design's numbers (never hard-code them), no state
written anywhere.
