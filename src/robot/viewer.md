# Viewing a run in rerun

Live or simulated, every run is drawn by [rerun](https://rerun.io) through
Newton's `ViewerRerun`: the robot's bodies and scalars at 50 Hz, packed into
few entities, see [stream.md](stream.md).
Teleop poses the model from the angles the arm reports (`Pose` in
`viewer.py`) and logs each joint's load; the sim logs each joint's torque, the
deflection of servo and series-spring joints, its own extras, the physics time
per step including motor control (`sim/step_ms`) and simulated seconds per
wall second (`sim/realtime`, smoothed). Below 1 the simulated arm moves
in slow motion even if the input loop keeps up.

At 50 Hz the bus gives physics 15 ms before reading the leader again.
The budget scales with the selected loop period. A step already running
finishes. The bus discards excess whole steps and carries fractional time
forward. `sim/dropped_s` totals the discarded wall time since launch.
The fixed step size and contact solver stay the same under load.

For the arm, `rod` (series `torque`) is the elbow torque the four rods carry together in
N·m: Kamino's summed constraint reactions, or the crank torque the Featherstone
tree applies in their place. Its series `{A-,A+,B-,B+}/force` split it over the rods
in proportion to their lever arms (N, tension positive), the minimum-norm
split equal rods settle into. A solver's own split of redundant reactions is
arbitrary and wanders by hundreds of newtons, so it is not shown.

The dashboard page embeds rerun's viewer of the service's stream next to the
controls, see [dashboard.md](dashboard/dashboard.md).

Where the stream goes is decided in this order:

1. `--rerun ADDRESS` streams to a running rerun server.
2. Else `$RERUN_ADDRESS`, the same thing from the environment.
3. Else `$GRPC_PORT`, which exo sets for its tasks, means the project's own
   rerun service on this machine: `rerun+http://127.0.0.1:$GRPC_PORT/proxy`.
4. Else the rerun service running on this machine, found through its state
   file (below), so a plain `uv run main sim` from any shell or checkout
   streams there.
5. Else the run isn't drawn and says so. It never opens a rerun window of its
   own: the dashboard is the one place a run is shown.

`--no-rerun` turns the stream off; `--rrd FILE` also records it to a file,
or only that with no server. A run prints the stream's address only when it
isn't the service's, so its one link is the dashboard's.
The stream is flushed every 8 ms (`FLUSH_TICK`) instead of rerun's default
200 ms, which is what made it look laggy.

## Overlays

The dashboard offers these controls in live teleoperation and every
simulation, including the [playground](play/play.md#overlays). Reach line
and Tip trail start off. Changes apply immediately and survive Restart.
The green reach label and blue tip or handle speed label stack just below
each base. Either label alone sits at the top. Clearance appears in blue
with or without speed.

- **Reach line** draws a green line at base level from the pan axis to
  the horizontal position of the farthest joint or fingertip, then vertically
  to that point. The label shows horizontal reach and signed height relative
  to the base in metres.
- **Tip trail** draws the primary fingertip's path in blue, fading with age.
  The label under the base shows current and maximum speed in m/s.
- **Fade time** sets the path duration and maximum speed window together
  (0.1–10 seconds, default 1). Increasing it reveals earlier motion.

In `sim --robot arm`, **Leader arm** shows the [SO-101 twin](play/play.md#the-so-101-twin)
1 m to the right, with both bases level and facing the same direction.
It starts on with `--play` and off otherwise. Hiding it also hides its
measurements and playground pedestal. The first download runs in the background.

The forearm tube and the tendon bank's guides (saddles, tube clamp and nose)
are drawn see-through, at the forearm's `opacity` in `arm.toml`, so the
tendon strands running inside them show; everything else is solid. Zone
colours keep that opacity.

Six gold tendons run from the bank through the tube. Three cross the wrist
to the anchor balls and three continue through purple Bowden housings to the
hand. The viewer samples the neutral routes once and bends the housings with
the wrist. At extreme angles these illustrative curves can stretch or pass
through parts. They do not affect physics or estimate cable loads.

In the arm simulation, **Arm colors** compares seven zones by modeled part
count, mass or joint inertia. Red is the minimum, blue the maximum. The scale
spans the zone totals for the selected metric and reference pose. Choose
**Original materials** to restore the normal view.

Use **3D zones** in the [parts report](dashboard/parts.html) with **Standard**
to see the corresponding numbers. The crank belongs to the turret, the rods
to the upper arm and the fingers to the hand. The colors project the closed,
two-finger benchmark onto the three-finger simulation. Inertia uses the chosen
reference pose even while the arm moves. Payload and playground are excluded.

The live view uses reported follower positions and sample timestamps.
Simulation uses the simulated poses and clock. The speed series keep
recording with the trail off as `tip/speed` and `tip/fastest`, or
`play/speed` and `play/fastest` in the playground.

## The service

`exo.json` declares a `rerun` service, the `rerun` task in `mise.toml`, which
is `uv run main rerun` (`service.py`): rerun's gRPC server on `$GRPC_PORT`,
which runs stream to, and the dashboard page on `$HOST:$PORT` (run by hand,
9876 and 9090). exo runs it on Home as a long-lived unit on fixed ports and
publishes both on the tailnet, so the dashboard works from any device and
survives restarts of the control loop. It uses no GPU; the sim is what costs,
so the sim stays a command you start and stop, never a service.

While it runs it writes its stream address and its page to
`$XDG_STATE_HOME/robot/rerun.json` (default `~/.local/state/`) and removes
the file on exit. Runs use it only if its port answers, so a file left by a
crash is ignored. Run by exo (`$PORT` set), the page it advertises, which
a run prints as `Dashboard:`, is the tailnet address exo publishes it at,
`https://<machine>.ts.net:$PORT/dashboard` from `tailscale status`; by hand it's
localhost. A supervised run advertises its control API the same way in
`run.json`, which is how the page finds it.

The page reads the live model and updates on the same port from `/live`.
The service subscribes locally to the gRPC server and keeps the latest state
for each entity, see [stream.md](stream.md). A chat's preview runs the same
service on the ports reported by the preview tool.

A run without `--rrd` survives restarts of the service. Rerun's SDK never
reconnects by itself and a new server has none of what was logged once, so a
run streaming to the service checks `rerun.json` every 2 s (`follow_service`),
and when the service has advertised itself anew it reconnects in a thread and
logs the model again. The page reopens its stream on its own side.
With `--rrd` the run keeps its file sink through a service restart. Start a
new run to stream to the restarted service.

Rules:

- Runs connect, never serve. One rerun endpoint per machine, declared once in
  `exo.json`, is the thing everything streams to.
- Keep the viewer out of the physics and the control loop: `sim.py` and
  `Pose` log to whatever viewer they are handed, `main.py` chooses it. A later
  training command reuses `open_viewer` and throttles its logging.
