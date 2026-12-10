# robot

The teleop package. `main.py` holds the commands and the control loop; its `main()`
is the `uv run main` script. `supervisor.py` runs that loop as a child process
(`python -m robot.main … --supervised`) behind the dashboard, see
[supervisor.md](supervisor.md).

The rest is split into [control/](control/README.md), the arm side of the loop,
[dashboard/](dashboard/README.md), the web page, and [arm/](arm/README.md), the
next arm's parameters and its Newton simulator (`uv run main sim`).

- Import with absolute `robot.` paths.
- No tests here; they mirror this tree under `tests/`.
- Machine files such as `ports.json` live at the repo root, not in the package.
