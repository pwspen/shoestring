# Viewing a run in rerun

Live or simulated, every run is drawn by [rerun](https://rerun.io) through
Newton's `ViewerRerun`: the robot's bodies each control frame, plus scalars.
Teleop poses the model from the angles the arm reports (`Pose` in
`viewer.py`) and logs each joint's load; the sim logs each joint's torque, the
deflection of servo and series-spring joints, its own extras, the physics time
per step (`sim/step_ms`) and how many times faster than the clock the physics
runs (`sim/realtime`; under 1 it falls behind and the arm slows).
For the arm, `rod/torque` is the elbow torque the four rods carry together in
N·m: Kamino's summed constraint reactions, or the crank torque the Featherstone
tree applies in their place. `rod/{A-,A+,B-,B+}/force` splits it over the rods
in proportion to their lever arms (N, tension positive), the minimum-norm
split equal rods settle into. A solver's own split of redundant reactions is
arbitrary and wanders by hundreds of newtons, so it is not shown.

The dashboard shows the rerun page next
to the joint table when it knows its URL (`--rerun-page URL`, `$RERUN_PAGE`,
or the service's page when the run streams to the service), else a note on
where the stream went.

Where the stream goes is decided in this order:

1. `--rerun ADDRESS` streams to a running rerun server.
2. Else `$RERUN_ADDRESS`, the same thing from the environment.
3. Else `$GRPC_PORT`, which exo sets for its tasks, means the project's own
   rerun service on this machine: `rerun+http://127.0.0.1:$GRPC_PORT/proxy`.
4. Else the rerun service running on this machine, found through its state
   file (below), so a plain `uv run main sim` from any shell or checkout
   streams there.
5. Else rerun's native viewer is spawned as a window, which needs a display.

`--no-rerun` turns the stream off; `--rrd FILE` also records it to a file.
The stream is flushed every 8 ms (`FLUSH_TICK`) instead of rerun's default
200 ms, which is what made it look laggy.

## The rerun service

`exo.json` declares a `rerun` service, the `rerun` task in `mise.toml`, which
is `uv run main rerun` (`rerun_service.py`): rerun's own server with its web
viewer on `$HOST:$PORT` and its gRPC endpoint on `$GRPC_PORT` (run by hand,
rerun's defaults 9090 and 9876). exo runs it on Home as a long-lived unit on
fixed ports and publishes both on the tailnet, so the view works from any
device and survives restarts of the control loop. It uses no GPU; the sim is
what costs, so the sim stays a command you start and stop, never a service.
Rerun works offline: the SDK bundles the viewer and the web page, nothing is
fetched.

While it runs it writes its stream address and its local page to
`$XDG_STATE_HOME/robot/rerun.json` (default `~/.local/state/`) and removes
the file on exit. Runs use it only if its port answers, so a file left by a
crash is ignored.

rerun's web viewer page doesn't know where its data is; it needs
`?url=rerun+http://HOST:GRPC_PORT/proxy`. So the service runs rerun's page on
an internal port behind a small front on `$PORT` (`front()`). A bare `/`
gets a page that rewrites itself to `/?url=` with the scheme and host the
browser used and `$GRPC_PORT`; everything else is passed through. The plain
address, such as exo's open button on the tailnet, shows the live stream. It
relies on exo publishing each port under its own number. rerun's gRPC server only answers browsers on localhost and
rerun.io, so the service also allows `https://*.ts.net:*`, the tailnet's
pages. A chat's `preview` task runs the same server on the chat's own ports;
the preview tool reports them.

Rules:

- Runs connect, never serve. One rerun endpoint per machine, declared once in
  `exo.json`, is the thing everything streams to.
- Keep the viewer out of the physics and the control loop: `sim.py` and
  `Pose` log to whatever viewer they are handed, `main.py` chooses it. A later
  training command reuses `open_viewer` and throttles its logging.
