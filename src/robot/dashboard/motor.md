# Supervised XDrive bench control

Open `/motor` from the same robot site as the other tools, using a browser
at the bench. The server owns the paired USB port. The browser sends
commands to the same site and needs no USB access. Close other serial
tools first. The [local updater](../xdrive.md) handles
first installation and recovery separately. Only the paired XDrive running the Rust bench
application can connect. The dashboard verifies the USB identity and
requires valid RUST1 telemetry before it offers a command.

Choose **Connect server USB**. Anyone who can access the robot site can
claim an available controller. Restrict site access to trusted operators.
The server checks the browser origin and opens the paired CDC device
exclusively. The connection identifier
is private to the page and expires on disconnect. It provides session
isolation only. The page never accepts arbitrary serial data or exposes DFU.

## Rust bench

Use the [Rust installation procedure](../xdrive.md#rust-bench-over-usb) and
[commissioning checks](../../../firmware/rust/rehearsal.md#commissioning).
The paired Rust board boots with the driver disabled. Connecting polls
snapshots at about 50 Hz by default. **Check** exercises the actual PWM pins with
the gate low. **Hold to run** raises the gate, calibrates and starts
driving automatically if the checks pass. Review saved settings first.
Release stops the drive. A fault requires inspection and a hardware reset.

For **APERTURE**, the live fault view and **Recent runs** show which pins
differed from the expected levels before shutdown. PB12 is the gate,
PA8–10 are high sides and PB13–15 are low sides. The phase and TIM1
count and direction describe the failing interrupt. The CSV includes
all seven readings and expected levels. The [firmware diagnostic](../../../firmware/rust/rehearsal.md#aperture-diagnostics)
needs a build that has it. Older reports lack these readings.

**Gate-off PWM restart** appears below the live status after Check. Inspect the final test, disabled pause and
first neutral sample. The phase pins should all read low during the pause.
PB12 must stay low throughout. On a restart fault, read the pin mismatch
alongside the timer preload values. Leave the board stopped for inspection.
The [restart sequence](../../../firmware/rust/rehearsal.md#gate-off-restart)
adds about 122 ms. A successful test cannot qualify powered switching.

The dashboard saves the diagnostic separately in the local history database
(`restarts`, bounded by the run history limit) even without a powered run.
The next drive's final report also carries the preceding check's evidence.

## Fit workspace

All mechanical parameters come from one joint fit of saved runs, see
[fitting.md](fitting.md).

## State view

The [installed hardware](hardware.md) is always drawn above the charts and
keeps moving while the gates are off. Angles are from hanging down, positive
clockwise in the drawing. With USB closed it shows the last pose in grey.

The shaft angle is measured. The upper link has no sensor, so the server
estimates it from the measured shaft motion and the recorded links, at the
50 Hz telemetry rate, and draws it dashed. The estimate starts from the marked
pose and cannot see a push, an obstacle or a link of a different weight.

The board does not know its angle after power-up, so each USB session assumes
the hardware hung still when it connected. With everything hanging still and
gates off, **Mark hanging** makes that exact. Marks last until USB closes
and write nothing to the board.

The diagram stays live when the chart is frozen. To inspect a past pose, open
**Recent runs** and move the chart cursor or time slider.

## Formula targets

A formula is the only way to enter a target. Pick what it controls, write
it, then **Check** and **Hold to run**. A constant is a formula such as `8`.
**Examples** fills in constants, sines, steps, pulses and sweeps. The
editor works disconnected, and each control type keeps its own formula,
unit and time in the saved settings. Recent runs and CSV record the
expression, units, duration, sample scale, checksum and the torque
conversion when used.

| Control | Formula output | Example |
| --- | --- | --- |
| Torque | q current in A or estimated output torque in N·m | `0.05*sin(2*pi*t)` |
| Velocity | Output rpm, before the velocity ramp | `8*sin(2*pi*0.5*t)` |
| Position | Degrees relative to the starting shaft angle | `5*sin(2*pi*t/T)` |
| Impedance | Rest angle in degrees, or a bias in A or N·m on the spring | `5*sin(2*pi*t/T)` |

N·m uses the installed hardware's torque per amp. The drive measures current
and rotor motion. Friction, load and gearbox losses affect shaft torque.
For a position move between two places, press **Mark A** and **Mark B**
with the shaft held there, gates off after a Check. **Move between** writes a
round trip that starts at the nearer mark. Later edits are ordinary
formula edits. Marks clear on disconnect, a recheck or a run, and cannot
see gearbox backlash or shaft slip.

Use `t` for elapsed seconds and `T` for total seconds. The editor accepts
arithmetic, `^` or `**` for powers, `%`, parentheses, comparisons, `pi`,
`sin` and `cos` in radians, `abs`, `sqrt`, `exp`, `sign`, two-argument
`min` and `max`, and `where(condition, yes, no)`. Both branches must
be defined. The server interprets only these operations. It checks each
sample from zero through T minus 1 ms. Faster changes can alias or disappear.

The purple preview shows the quantized request. Orange shows current slew
or the velocity ramp from rest, without feedback, saturation or thermal
derating. Position sets a new destination each millisecond. Available speed
and torque determine tracking. The preview cannot predict measured response.

**Check** loads the profile with gates off. The buffer
allows up to 40 s. The check itself uses fixed synthetic inputs.
Playback starts on the first mechanical update after calibration.
Check again after edits and before another formula run.

**Loop** starts the formula over at T, with `t` back at 0, until you stop
the run. A formula that ends away from its first value jumps there, within
the velocity ramp or current slew. Torque, velocity and position loop on
the board, which needs firmware that reports `loop=1`. The server loops
impedance itself. Recent runs keep the latest reports of a long loop.

An impedance formula is not loaded. The board's profile player covers
torque, velocity and position, so the server evaluates the formula at the
drive's elapsed time and sends it with each held report, about 50 times
a second. The spring itself still closes at 1 kHz on the board. A report
that arrives late delays the target, so keep impedance formulas slow.

In live plots and history, purple dashes show the board’s sampled request
in mA, °/s or °. Current plots also show the final q request in gray.
Select Raw to remove averaging. A 50 Hz report can miss short pulses.

## Control settings

With the paired two-stage firmware, PWM, shunt sampling and current
protection run at 20 kHz. The encoder and current PI run at 10 kHz
during PWM. Each new duty lasts two carriers. Revalidate gains at low
current after a firmware change. Current P accepts 0.01 to 100
and Current I accepts 0 to 10,000. The defaults remain 0.55 and 1,150.
High gains can cause oscillation and voltage saturation. Check exercises
fixed gains with synthetic inputs and cannot validate a tuning choice.

The mechanical controller runs at 1 kHz. Velocity and position use the
acceleration per amp of the [installed hardware](hardware.md). The observer
bandwidth starts at 10 Hz.
Minimum response is 125 ms for speed and 186 ms for position. Torque
mode bypasses the observer.

**Sustained** is the thermal baseline for excess I²t and derating.
Even at zero speed, the controller can request the full peak current.
Setting the baseline equal to peak means steady current at peak alone adds
no excess I²t. Review both saved settings before enabling the motor.
Release Run and confirm gate-off before clearing an obstruction. The shaft
can accelerate suddenly when resistance disappears.

The observer keeps estimating disturbances at rest. In velocity mode the
reference advances at the selected ramp rate until it reaches the signed
target, including during a stall or voltage saturation. Position mode
keeps its destination. Normal q current changes are limited to
`slew_ma_per_ms` in `firmware/rust/limits.toml`.
Crossing the moving velocity reference alone leaves that limit in place.

**Speed limit** can indicate a projected overshoot of the final velocity
target or the absolute speed guard. These can reduce accelerating current
toward zero at up to 400 A/s. Speed can still exceed the target after a
stall. See the [release simulations](../../../firmware/rust/rehearsal.md#native-validation)
before choosing limits. Never release a restraint while driving.

After power-up settling, the controller requires 20 consecutive valid
encoder frames within 100 ms. Check and Run can start as soon as the
controller reports ready, even while the shaft is moving. A single invalid
frame after acquisition trips the controller. Current offset calibration
still runs before every powered start. The board tracks position through
calibration and starts the controller with measured speed. Speed and
travel limits apply even if the shaft is already moving. The USB firmware
installer separately requires a stationary shaft.

## Watching inertia converge

The live panel and Recent runs show a read-only iterated extended Kalman
filter (EKF) and the latest 400 LADRC disturbance samples. The EKF starts
from the hardware's gain on each run. Inertia in kg·m² is the hardware's
torque per amp divided by the fitted gain.

The EKF uses the mechanical model below with log gain as the first state.
It updates from measured q current and angle using non-overlapping triangular
windows with shared boundary samples. It accepts speeds from 0.01 rad/s
for slow sweeps, excludes limiting, gaps and reversals, and discounts previous
information by 0.999 per window. The starting log gain has unit standard
deviation. Measurement variance adapts to innovations with a 3 mA standard
deviation floor. Errors above five predicted standard deviations are skipped.
The trace retains the latest estimate and thins older points on long runs.

The shaded 95% band is approximate and conditional on this model, noise and
prior. Repeated cycles can narrow it even with systematic errors. A single
sine on a short arc can make acceleration almost proportional to gravity.
Try two periods, compare the rolling fit when its coverage checks pass and
investigate disagreement. Both use the same sensors. Replay uses the saved
samples, so missing or truncated history can change the result. LADRC keeps
the original gain throughout.

## Impedance and host estimates

Do the [fixture checks](#running-the-unloaded-fixture) first. Use the same
installation throughout a fit. Saved settings cannot start a run. Host estimates use existing shunts, bus ADC, rotor
encoder and PWM counts. They require no external measurement instrument.
They do rely on the existing phase alignment, current scale, sense polarity
and gearing. They cannot validate the electrical safety of the installation.

### Impedance

Choose K in A/rad and B in A·s/rad at the gearbox output. The formula
moves the rest angle, or adds a bias when its unit is A or N·m. The
angle origin resets at each drive start.

The board computes `Iq = bias + K × (rest − angle) − B × speed`
at 1 kHz without disturbance cancellation. Multiply K and B by the
effective Nm/A for stiffness and damping in torque units. Quantization,
the velocity filter, the current slew, saturation and friction all affect
the felt response. High gains can oscillate. History records the most
recent transmitted target in `stream_` columns. The measured q request
reflects the local loop and limits.

### Continuous rod model

With the bare motor or a rod, expand **Mechanical model** above the plots
during a run or in **Recent runs**.
The server uses measured q current and rotor-derived output position. It
starts fresh on each enable because the output angle resets. It also
recomputes the final fit for completed runs using the current fit settings.
These estimates never write drive settings or change LADRC.

For one rigid, offset load, with output angle θ in radians, the model is

```text
Iq (mA) = a α + b ω + c sign(ω) − G sin(θ − up) + bias
```

Here α is output acceleration and ω is output speed. The gain is 1000/a
rad/s²/A. The other terms give viscous drag, sliding friction, gravity and
constant load or sensor bias. Separate sine and cosine coefficients give
gravity amplitude G and the angle of the heavy end pointing up relative to
the start of this run. A weak gravity signal leaves up unresolved.

The background log worker compares adjacent changes in angle over time
and averages current and gravity with matching triangular weights. The
default window spans six sample intervals at 50 Hz. Gaps, reversals,
near-zero speed, high d current, low voltage margin and current, voltage
or thermal limiting break the window. Every 500 ms and at stop, the
server fits the last 30 seconds, then downweights isolated large errors
and refits. The RMS error includes all accepted windows, which overlap.

The fit needs a wide arc, acceleration changes and both directions of
travel to separate sliding friction from bias. It can disappear as useful
motion ages out. Contact, backlash and changing loads can look like
friction or gravity. The model cannot measure static breakaway torque
or separate inertia from torque constant. Tune the horizon, cadence and
quality checks in `[identification.rod]`, the shared filters in
`[identification.mechanical]` and the gravity threshold in
`[identification.fit]` in `motor-control/motor.toml`.

### Uncertainty and Auto-identify

Expand **Mechanical model · Auto-identify** in live telemetry or a saved
run. Shadow analysis runs automatically in the log worker and during replay.
It has no command mode, USB connection or path to change a setpoint.

Each ± value is an approximate marginal 95% interval. The server slides a
deletion block along controller time, removes the observations ending in
that block and computes the change in the six fitted coefficients with the
final robust weights held fixed. It scales the outer products of those
changes by the time step divided by block duration. The block spans at
least one measurement window. A Student t multiplier uses the number of
block durations of accepted motion to approximate degrees of freedom.
Losing rank on deletion leaves the fit visible without intervals or a plan.

The matrix uses the same units as the six displayed values. A local
linearization converts coefficient covariance into gain, gravity amplitude
and direction covariance. Direction uncertainty wraps around zero. Weak
gravity or poorly determined inertia can leave an interval unresolved.
Switch to correlation to compare entries across units. Short runs, longer
correlations, contact and model errors can make these intervals optimistic.

**Auto-identify** compares eight hypothetical excursions from rest at the
last drive angle. Each makes two smooth out-and-back moves on the same
side, either evenly timed or slow then fast. The candidates vary the sign
and use full or half of the allowed span. The server checks run duration,
travel, speed and ramp, then screens predicted current against peak and
sustained limits and q voltage against available margin. It estimates
voltage from measured speed, q current and q voltage in the same run.
These screens omit actual tracking, transient peaks and winding temperature.
They cannot establish that a motion is safe.

For the current weighted design information F and predicted window rows B,
the D-optimal score in bits is half the base-2 log of
`det(F + BᵀB) / det(F)`. One bit corresponds to halving the ideal joint
uncertainty volume. The comparison assumes equal noise, perfect tracking
and retaining the current data. The actual intervals use the block method
above and can change differently when old observations expire. Configure
block timing and candidate geometry in `[identification.shadow]`.

## Shared settings

The page loads shared defaults from the server on open. Valid edits save
automatically after a short pause. **Saved** confirms the server wrote
`motor-control/config.json` in the project root. Reload other browsers to
pick up changes. The latest successful save replaces the whole form.

Gains, warnings, limits and **Ramp** are shared by every
control type. Each type keeps its own formula, speed limit, travel stop
and, for impedance, its spring. **Ramp** sets how fast the velocity
reference changes and applies to velocity only.

A saved setting that no longer exists is ignored and a new one takes its
default.

A speed limit trips in torque and impedance modes. In velocity and
position modes it limits accelerating current and cannot prevent overshoot.
The file stores integer USB units and optional idle draw in mA.

### Configuring the bench

Edit [motor-control/motor.toml](../../../motor-control/motor.toml) in
the robot project while disconnected. Reload the motor page before
connecting. A stale page or connection cannot start another run. Active
motion keeps its original settings.
No restart or reflash is needed. Use the units printed on the control.

Every setting has one name, shown under its label on the page. The same
name is the key in `motor.toml`, `config.json` and
`firmware/rust/protocol.toml`, and every error uses it. Fields, their
units and the modes are declared in [motor_fields.py](motor_fields.py).
Only the hardware ceilings in `firmware/rust/limits.toml` cap a value.
Everything else needs to be positive, or zero where that means off.

- `[defaults]` holds starting values for unsaved settings and
  `[defaults.<mode>]` a mode's own where they differ.
- `[formulas]` holds the first formula of each control type.
- `session.toml` holds `[supervision]` and `[telemetry]`, which control
  hold timing, polling and gap detection, and `[display]`. Changing polling
  also changes live impedance update cadence.
- `[history]`, also in `session.toml`, sets retention. Lowering it can discard saved data on the next run. Export important runs first.
  `[identification.*]` sets offline fit criteria. Reanalysis uses current
  thresholds and the recording's original polling cadence.
- `[display]` controls chart windows, averaging and settings-save timing.
  After tightening bounds, correct flagged saved values before saving.
- The Rust command format and independent hardware protections still apply. Bounds outside the firmware envelope require
  firmware work.

Space on Run or the page holds motion until release. While waiting for
readiness another press is consumed without scrolling or queuing motion.
Use a fresh press once ready. Other controls keep their keyboard behavior.

## Running the unloaded fixture

Use only the original GIM8108-8 with the unchanged phase order, J4 wiring
and MT6701 mounting from the alignment test. Leave J4 pin 5 free. Bolt
the motor down with nothing on the shaft. Use a fused, current-limited
24 V supply and a separate, reachable cutoff. Keep clear. Use the cutoff
for unexpected movement, heating, sound or loss of supervision.

1. Connect and run the gate-off check. It exercises
   the PWM logic and current controller with synthetic feedback for half a second.
   Check the timing margin. The check cannot verify the power MOSFETs.
2. Select torque, velocity or position and set the signed target with gates off.
   Torque uses q current in mA. Velocity uses output rpm. Position uses
   output degrees relative to the start of this run. The rotor encoder
   and nominal 8:1 ratio give an estimate, subject to gearbox backlash.
   Leave **Drive time** blank for hold only. A set time (100–3,600,000 ms)
   starts after calibration and requests Stop on expiry. Keep holding to
   run. Release always requests Stop, including before the timer expires.
   Start with low settings, verify tracking and stopping, and check the
   motor temperature independently.
3. Before each run, verify all three phase voltages below 8.5 V relative
   to DC negative. Remove probes and keep clear.
   Hold the Run button or hold Space with the page or Run button focused.
   Space leaves other controls alone. Click a blank area after editing.
   A new enable measures offsets for about 122 ms before applying PWM.
   Release to request zero current and gate-off. Wait for confirmation.
   The Stop button is a software request. It cannot replace the cutoff.
4. Inspect current tracking, speed, direction and shutdown before another
   run. A fault latches off. Investigate before resetting. Disconnect
   the page before using the updater. Remove power and verify discharge
   before touching wiring.

## Percentage settings

While idle, drag a dot or edit its exact value. The end ticks mark the
available slider range. A row shows its bounds while you edit it. The
current and voltage sliders also show the percentage there. Voltage
sliders become available with live bus telemetry.

The active command, limits and gains share a pane. Telemetry scrolls
independently. On very short screens the settings can scroll above
the fixed Check, Hold to run and Stop buttons. **Limits** shows the combined
voltage budget and effective values when scaled. **Fixed** opens the
independent protection thresholds. Changing warning levels cannot move
a fault threshold.

The current limit uses 7 A as 100%,
matching the motor's rated current and
the controller's q command ceiling. A torque formula must fit inside
the selected current limit. The 350 W, 24 V supply provides about 14.6 A
DC at rated power. This does not establish a safe continuous phase
current or guarantee protection against current peaks.

Both voltage axes share a budget of about 8.94 V at 24 V with
[asymmetric PWM](../../../firmware/rust/rehearsal.md#pwm-and-low-side-current-sensing).
Setting both to 100% gives about 6.32 V per axis after scaling.
The 9.69 V input ceiling covers the highest allowed bus voltage.
Update firmware and dashboard together. Review saved limits before Run.
Previously scaled entries can now apply more voltage at the same settings.
Voltage percentages follow the bus while idle. Direct entries in volts
stay fixed. Holding Run sends the resulting mV and mA once, and the firmware
continues to enforce the combined budget as the bus changes.

## Inspecting telemetry

Hover over any trace to read all plots at the same sample.
The average selector defaults to a trailing **1 s avg** of the 50 Hz
reports for A, A err, Iq, q target and q err. Shorter windows show faster
changes. Choose **Raw** to inspect peaks, even on a frozen plot. Cursor
readings follow the selected view. The signed mean can cancel opposite
errors. It uses available samples since the last gap, run or state change.
Each average shows **mean ± one population standard deviation** of the
same reports once at least two are available. Toggle **±1σ** to show or
hide the shaded range around each solid averaged line. Iq shading follows
measured current. Its dashed target has a separate numeric deviation.
The spread describes variation in the window, including changes in the
command. The dashed tolerance lines remain independent.
Position, speed, tolerance lines, power estimates and the final trip
sample stay unaveraged. This affects display only.

The tag right of each plot is the current reading of its line, at the
line's height. It follows the selected average, except for position. While
you hover, it reads the line at the cursor.

Vertical scales step through 1, 2 and 5 times powers of ten. A scale grows
as soon as the data needs it. It shrinks only when the data uses under a
fifth of it and more than 2 s of drive motion is in view. Scales carry over
between runs so that heights stay comparable. **Refit scales** fits them to
the data in view.

Output motion uses degrees. One output rpm is 6°/s. A estimates the
change in velocity over successive 50 Hz reports using the controller
clock. It is noisy at low speed and unavailable across gaps, run changes
and fault boundaries. A err estimates commanded acceleration minus A
in velocity mode, using the ramp reported by the controller. The estimated
disturbance uses the N·m/A of the recorded hardware. Its chart
[splits it](disturbance.md) into gravity, friction and the other parts.
The DC estimate uses the sampled d/q voltage and current. Enter measured
idle draw to include it. Use a supply meter to verify actual power.

## Supervision

By default the browser receives about 50 samples per second over one telemetry
stream. While Run is held, it echoes a new device timestamp about every
40 ms, starting with the first acknowledged offset or drive sample.
During impedance control it sends on each fresh report batch.
It can send the next echo while the previous HTTP reply is in flight.
Reading telemetry alone cannot keep the motor running. Reconnecting
never starts motion or clears a controller fault.

- **Hold signal delayed** means the server requested Stop. It rejects
  echoes more than 80 ms behind the newest report and accounts for
  serial delay. It also requests Stop when telemetry shows 160 ms
  without a renewed hold. Check for confirmation of gate-off.
- The firmware accepts commands up to 120 ms old. A hold expires after
  200 ms, including offset calibration. Loss of USB DTR trips **USB**.
- The protection panel lists the independent trips and warnings.
  The q and d thresholds set warnings only. A fault freezes the final
  report. A reconnect can read that report and cannot clear the latch.

## Saved runs

**Recent runs** opens a read-only page at `/motor/history`. Anyone with
site access can review and download logs without connecting to USB.
Refresh to get a new snapshot. The server records each dashboard RUN
after it writes the command, including runs released during offset
measurement. Checks, idle monitoring and runs from other clients are
excluded. A new run is independent even if a reset reuses a device tick.

Select a run and move **Window end** to review earlier reports. The
window starts out at the last sample, with raw readings. Hover or use
the arrow keys on a plot to inspect the selected report. Plot timing
uses device ticks, with elapsed time from the first retained sample.
Server times for Stop and report receipt are relative to the RUN write.
They include USB and scheduling delays. The first Stop write can come
from the dashboard, delayed hold supervision or disconnect. The controller
can also stop independently. A Stop write alone cannot confirm gate-off.

Each run also keeps the board's 1 kHz records from the first to the last
millisecond of drive: counts, currents, voltages, the request, the reference
and the observer's speed and disturbance. **1 kHz CSV** downloads them in the
units of [protocol.toml](../../../firmware/rust/protocol.toml). The page
counts milliseconds that never arrived. Plots still use the 50 Hz reports.
The [fit workspace](fitting.md) uses the records when a run has them.

**Reports CSV** includes raw [protocol fields](../../../firmware/rust/rehearsal.md#usb-protocol),
`set_` command parameters in wire units, UTC start, server `elapsed` seconds,
Stop timing and outcome. The first matching idle or fault ends the log.
Disconnected or incomplete logs lack a confirmed terminal report. A
50 Hz run log cannot reconstruct the final 40 control cycles of DECAY.

By default the server keeps the latest 50 runs and the last 30,000 reports per run
with their records (about ten minutes, 60 MB) in `motor-control/runs.sqlite3`. Download important
runs before they expire. Partial history marks omissions or device gaps
over 1.5 report periods (30 ms by default). A bounded queue feeds a background writer. Overload and
storage errors show a warning and may lose entire runs. Abrupt shutdown
can lose queued reports and leave an incomplete log.
