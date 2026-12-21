# Robot arm tools

The [rerun service](../viewer.md) hosts the site at the address exo publishes
or http://127.0.0.1:9090/ when started by hand with `mise run rerun`.
The homepage links to every tool, even with no run connected.

- `/parts.html` compares mass and joint inertia. The [report](parts.html)
  also works offline.
- `/bom` is the bill of materials `uv run main cad` writes to `build/bom.md`
  and `build/fasteners.md`, built from the arm model on first request and
  rendered by `bom.py`.
- `/dashboard` opens the live controls. Runs print this direct link.
- `/motor` runs [supervised motor tests](motor.md) through the server's USB port.
- `/angle` graphs the external MT6701 on the [XDrive Mini](../../../hardware/xdrive.md).
  Use the USB port on the server. Close other serial monitors first. The reader sends
  no commands and expects the encoder firmware's 115200 baud gate-off reports.
  The graph shows one rotor turn, with breaks at wraparound, faults and
  timeouts. The error counters include samples between USB reports.
  The fixed 1 kHz SSI diagnostic reports a live sample up to 50 times a
  second. Sample rate includes failed attempts. The board measures elapsed
  time, longest gap and longest read over each 1,000 sampling intervals.
  Timing reports cannot refresh an old angle or keep a lost signal live.
  The SPI3 diagnostic adds the bus clock, target sample rate, maximum
  callback work within the 50 µs tick and cumulative timing overruns.
  Counters restart when the operator changes the firmware test profile.
  The dashboard stays read-only. Close it before selecting a profile
  over serial as described in the [SPI3 test](../../../hardware/xdrive.md#spi3-test).
  The I²C diagnostic reads the two angle registers only. Field faults show
  as N/A because these registers omit the SSI frame's magnetic status.
  The CSN diagnostic holds HIGH and LOW for five seconds each, then tests
  SSI and I²C. The countdown comes from the board. PB2 readback is on the
  controller side of R35. Use a DC meter at the sensor to check pin 8.
  Each interface has its own counters, hidden during the two meter holds.
- `/depth` shows the depth camera plugged into the service's machine, see
  [Depth camera](#depth-camera).

## Live dashboard

The dashboard follows the current `uv run main` or `uv run main sim` session.
When idle, it picks up the next run automatically.

The left side is rerun's web viewer of the service's stream, the
`@rerun-io/web-viewer` package at the SDK's version, which `web_viewer.py`
downloads once into `~/.cache/robot/` and checks against the npm registry's
checksum. Everything the run logs is an entity there to show, hide and
rearrange with rerun's own controls. When the service restarts, the page
reopens the stream by itself.

The right side holds the controls. `page.py` relays them to the run's API
(`dashboard.py`, `--port`, default 8000, localhost only), which it finds in
the run's `run.json`.

During SO-101 simulation or replay, **Motor status** shows all nine joint
angles. The blue dot follows measured position. The amber mark shows the
target after the arm's pose constraints, before load limiting. Endpoints
show each joint's full range. For example, bending the wrist can reduce
how far it can move sideways.

Drag to set an angle. The loop keeps the difference from the current
leader or replay pose as a trim, applied after any inverse kinematics.
Press **0** to clear every trim. [Keyboard controls](../robots/leader.md#keyboard-trims)
stay active on the sliders and over the viewer.

Turn on **Bounce** for any combination of joints to sweep their targets
back and forth. **Keyboard & Bounce speed** scales held keys and active
sweeps together. Set it to 0 to pause, 0.25 for quarter speed or 1 for
each joint's full no-load speed. The hand demo keeps its five-second period.
Pose constraints can shorten a sweep and load limits can slow the arm. Other joints keep
following the leader or replay with their existing trims.

Turn Bounce off to keep the trim reached so far. Dragging the slider or
using the joint's keys also stops its sweep. Press **0** to stop all sweeps
and clear trims. Sweeps run in the simulation and continue if you close
the dashboard. Restarting the control loop clears them.

**Hand demo** loops every five seconds. It makes a fist, opens, draws
the fingers together, splays them, then wiggles the thumb twice and the
opposing pair twice. The pair shares one curl drive. During the first clench
the wrist eases into a tall oval, tracing one lap per loop. It reaches ±80°
up and down and ±30° sideways, with less travel on diagonals.
The demo replaces finger and wrist bounces. Forearm roll and the rest of
the arm stay under your control. Toggle it off to keep the current trims.
Using any finger or wrist slider, key or Bounce button also ends the demo.
**0** stops it and clears all trims.

Snapshots carry joint readings, degree ranges in `ranges` and offsets in
`manual`, plus active joint names in `bouncing`. The page posts held keys,
a shared keyboard and bounce speed fraction (0–1), optional absolute `angles` and optional
`bounce` changes (joint name to boolean) to `/axes`. A `hand_demo` boolean
starts or stops the loop. Snapshots report its phase as `hand_demo`
or null when off.

A tab opens at the current model and pose, then requests updates as it draws.
A slow tab skips stale poses independently of other tabs. For full history
use `--rrd FILE` (see [stream.md](../stream.md)). For joint telemetry, pass `--log loads.csv`: every loop
cycle is written as one row (`t`, `hz`, then `<joint>.<key>` for position, leader
target, goal, limited, load, current, temperature, voltage, velocity, status). Slow
registers are blank until first read.

`dashboard.py` streams snapshots over Server-Sent Events at most 20 times a second;
`dashboard.js` builds the whole page, since the repo only holds Python/JS sources.
Standard library only, no JS build.

Under the title, **Start / Stop / Restart** control the loop process, with its
output shown when it stops or crashes, see [supervisor.md](../supervisor.md).

In every run, **Reach line**, **Tip trail** and **Fade time**
apply independently of the Settings form. Arm simulations also offer
**Leader arm**. See [Overlays](../viewer.md#overlays).

The **Settings** form changes the loop rate, load limit and grip
limit while teleop runs, see [settings.md](../control/settings.md).

## Depth camera

`/depth` draws the live depth map of a [MaixSense A010](../depth/a010.md)
on the machine the service runs on, at the module's top rate of 19 frames a
second. The service opens the camera's serial port while a browser has the
page open and closes it when the last one leaves, giving the module's own
screen back. `depth.js` builds the page like `dashboard.js` does, with no build
step.

The **port** list is `/depth/ports`: USB serial devices with the arms from
`ports.json` left out and FTDI bridges, which the A010 has, first. The first
one is opened; with none the page looks again every two seconds. Frames come
over Server-Sent Events from `/depth/events?port=…&unit=…`, each with the
feed's status (measured rate, errors), as 8-bit pixels the page colours from
red near to blue at 2.5 m, black for no return. Hovering a pixel reads its
distance in millimetres.

The **unit** menu posts `/depth/settings`: `auto` is the module's square-root
scale, finest close up; `1`…`9 mm per step` are linear scales that reach as far
as 255 steps go.
