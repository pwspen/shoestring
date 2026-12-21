# Supervised XDrive bench control

Open `/motor` from the same robot site as the other tools, using a browser
at the bench. The server owns the paired USB port. The browser sends
commands to the same site and needs no USB access. Close the angle page
and other serial tools first. The [local updater](../xdrive.md) handles
installation separately. The page reads the controller version before sending commands. SERVO3 adds
adjustable run limits. SERVO4 adds a higher velocity P ceiling and an
estimate of bridge input current. SERVO5 changes current supervision and omits
the recorder. SERVO6 adds mechanical LADRC and keeps SERVO5 supervision.
SERVO2 still uses its original ranges
and packet format. Older controllers are rejected.

Choose **Connect server USB**. Anyone who can access the robot site can
claim an available controller. Restrict site access to trusted operators.
The server checks the browser origin, opens the paired CDC device
exclusively and checks the firmware marker. The connection identifier
is private to the page and expires on disconnect. It provides session
isolation only. The page never accepts arbitrary serial data or exposes DFU.

## Rust bench

Use the [Rust installation procedure](../xdrive.md#rust-bench-over-usb) and
[commissioning checks](../../../firmware/rust/rehearsal.md#commissioning).
The paired Rust board boots with the driver disabled. Connecting polls
snapshots at about 50 Hz. **Check** exercises the actual PWM pins with
the gate low. **Hold to run** raises the gate, calibrates and starts
driving automatically if the checks pass. Review saved settings first.
Release stops the drive. A fault requires inspection and a hardware reset.

Rust uses the same output units, peak and sustained current settings
and explicit session gain as SERVO7. The observer is fixed at 10 Hz.
Minimum response is 125 ms for speed and 186 ms for position. Torque
mode bypasses the observer. The DC estimate uses sampled d/q voltage
and current. The plots show q headroom and estimated disturbance torque.
Rust omits the SERVO7 electrical prediction and residual traces.
**Sustained** is the thermal baseline for excess I²t and derating.
Even at zero speed, the controller can request the full peak current.
Setting the baseline equal to peak means steady current at peak alone adds
no excess I²t. Review both saved settings before enabling the motor.
Release Run and confirm gate-off before clearing an obstruction. The shaft
can accelerate suddenly when resistance disappears.

The observer keeps estimating disturbances at rest. The velocity reference
ramps toward a goal at most one response time of acceleration ahead of
measured speed. The position goal stays fixed. When speed exceeds the
velocity ramp or position speed ceiling, the speed limiter can reduce
accelerating current toward zero at 400 A/s. This cannot guarantee a hard
speed bound. Normal current changes remain limited to 4 A/s.

After power-up settling, the controller requires 20 consecutive valid
encoder frames within 100 ms before beginning the stationary check.
After that first acquisition a single invalid frame trips the controller.

## Shared settings

The page loads shared defaults from the server on open. Valid edits save
automatically after a short pause. **Saved** confirms the server wrote
`motor-control/config.json` in the project root. Reload other browsers to
pick up changes. The latest successful save replaces the whole form.
Each mode remembers its target. Lowering a limit past an inactive target
resets that target to zero. Percentage inputs save the corresponding
physical values. The file uses USB integer units plus the optional idle
draw in mA. It cannot start, resume or change a running command.

Space on Run or the page holds motion until release. While waiting for
readiness another press is consumed without scrolling or queuing motion.
Use a fresh press once ready. Other controls keep their keyboard behavior.

## SERVO6 and SERVO7 motion settings

The [firmware protocol](../../../firmware/xdrive/protocol.md) defines the
observer and command units. Torque mode still commands q current directly.
Velocity and position require the following three inputs.

- **Response** is ideal 2% settling time in ms. Velocity ramp, speed,
  current and voltage limits can all lengthen the actual move.
- **Observer** is the frequency in Hz of the three observer poles.
  Faster estimation increases sensitivity to encoder noise. The page shows
  the minimum for the selected mode and response. The two shared defaults
  (500 ms and 10 Hz) are engineering choices awaiting hardware validation.
- **Acceleration per amp** is estimated output rad/s² per measured q amp.
  Use a gain identified for this motor and load. Rotor acceleration per amp
  must be divided by eight. This field is cleared on disconnect, excluded
  from shared settings and required again before motion. No gain has been
  established on this bench. An incorrect estimate can cause oscillation.

The signed disturbance reading includes friction, load, model error and
noise. It cannot distinguish external force. The gate-off rehearsal uses
a synthetic plant input and cannot calibrate b0. Validate loop timing,
current tracking and shutdown independently before powered motion tests.

## SERVO7 limits

**Sustained** sets the blocked-motion ceiling and the baseline for
excess current exposure. The page starts at 100 mA, limited to the
selected peak. Verify both limits for the fixture before use. The motor
has no winding temperature feedback. These are provisional bench settings.

With little encoder motion for 100 ms despite delivered torque, **Blocked
hold** reduces compensation and limits drive current using the entered
motor gain. The velocity ramp restarts from zero when motion returns.
Position keeps the original destination. Motion can resume **while Run
is held**. Release to stop before clearing anything. Never restrain the
output by hand. This cannot guarantee safe contact force or release speed.

**Excess I²t** counts measured d/q current squared above the sustained
baseline, including during Stop. The controller budgets for current
ramp-down, derates all modes at 80% including that reserve, and trips
at 1 A²s measured excess. It recovers only while idle. Reboot clears the
estimate even if the motor is still hot. See the [governor and electrical
model](../../../firmware/xdrive/protocol.md#servo7-constraints-and-diagnostics).

**Drive diagnostics** appear in live and saved plots. Compare measured q
with the shadow prediction, its RMS error across the 20 kHz samples, q
voltage headroom and estimated disturbance torque. The latter assumes
1 N·m/A and includes model error. These estimates cannot establish motor
health. On Q_RESPONSE inspect the signed 10 ms means and time at the q
voltage limit. A saturated controller can lack authority for several
reasons. The electrical model has no authority to suppress a trip.

## Running the unloaded fixture

Use only the original GIM8108-8 with the unchanged phase order, J4 wiring
and MT6701 mounting from the alignment test. Leave J4 pin 5 free. Bolt
the motor down with nothing on the shaft. Use a fused, current-limited
24 V supply and a separate, reachable cutoff. Keep clear. Use the cutoff
for unexpected movement, heating, sound or loss of supervision.

1. Connect and keep the shaft still. Run the gate-off check. It exercises
   the PWM logic and SimpleFOC with synthetic feedback for half a second.
   Check the timing margin. The check cannot verify the power MOSFETs.
2. Select torque, velocity or position and set the signed target while stopped.
   Torque uses q current in mA. Velocity uses output rpm. Position uses
   output degrees relative to the start of this run. The rotor encoder
   and nominal 8:1 ratio give an estimate, subject to gearbox backlash.
   The page uses a zero duration so there is no fixed run timer.
   Start with low settings, verify tracking and stopping, and check the
   motor temperature independently.
3. Before each run, verify all three phase voltages below 8.5 V relative
   to DC negative at rest. Remove probes and keep clear.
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
available slider range. Hover or focus a control for its bounds. The
current and voltage sliders also show the percentage there. Voltage
sliders become available with live bus telemetry. The signed target
slider spans the active mode's limits and shows percent of rated current
in torque mode.

The active command, limits and gains share a pane. Telemetry scrolls
independently. On very short screens the settings can scroll above
the fixed Check, Hold to run and Stop buttons. Open **Command settings
and limits** under Protections for the voltage budget and P preview.

Both the signed torque target and the
current limit use 7 A as 100%, matching the motor's rated current and
the controller's q command ceiling. The target must fit inside the
selected current limit. The 350 W, 24 V supply provides about 14.6 A
DC at rated power. This does not establish a safe continuous phase
current or guarantee protection against current peaks.

For SERVO2, 100% voltage is 3 V per axis. From SERVO3 the two axes share
a budget of about 5.14 V at 24 V, based on the measured bus and available
PWM time. Setting both to 100% gives about 3.63 V per axis after scaling.
Voltage percentages follow the bus while idle. Direct entries in volts
stay fixed. Holding Run sends the resulting mV and mA once, and the firmware
continues to enforce the combined budget as the bus changes.

## Velocity gain and DC input

Velocity P accepts 0.01–10 on SERVO4 and SERVO5 and 0.01–0.5 on older firmware.
The default stays at 0.16. This gain also affects the inner velocity
loop in position mode. The preview uses the magnitude of the final
target in output rpm times 8 × 2π/60 times P. It assumes a stationary
rotor, ignores I and D, and precedes slew and current limits.
At 3 rpm, P of 0.10 alone requests about 251 mA. A higher P can
amplify encoder noise and produce oscillations even at low current.
Use small increments, release between runs and stop at the first
reversal, growing oscillation, unexpected sound, heating or fault.

The DC estimate follows the plot cursor. SERVO4 and later average duty-weighted
phase currents over the active samples in each 20 ms report interval.
SERVO3 approximates bridge power from each report as 1.5 × (Vd Id + Vq Iq)
and divides by bus voltage. SERVO2 lacks this telemetry. Rehearsals and
offset measurements supply no estimate. At idle only a supplied baseline
is shown. Enter the controller's measured idle draw in mA to add it to
the signed bridge current. Estimated total watts equal estimated amps
times measured bus volts. Neither estimate captures all switching and
conduction losses. Small values can be dominated by offsets, dead time
and current ripple. Verify actual supply draw and regeneration with a
DC meter. Do not use the estimate to set protection thresholds.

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
Position, speed, tolerance lines, live numbers, power estimates and the
final trip sample stay unaveraged. This affects display only.

Output motion uses degrees. One output rpm is 6°/s. A estimates the
change in velocity over successive 50 Hz reports using the controller
clock. It is noisy at low speed and unavailable across gaps, run changes
and fault boundaries. A err estimates commanded acceleration minus A
during SERVO3 and later velocity runs. SERVO7 reports its actual ramp, including
pauses and resets. SERVO3 through SERVO6 use the submitted velocity
ramp, starting halfway between the last offset and first drive reports.
This can shift the ramp timing by about 10 ms. The trace is blank when
the transition was missed or there is no velocity ramp to compare.

The current plots show the measured and requested q currents and their
signed difference (requested minus measured), with dashed q tolerance
lines. This is a current tracking error. A change in load can change both
currents together with little error. Inferring external force would also
require accounting for inertia, friction, torque calibration and leverage.

Times are relative to the newest
sample in view. Click, drag or choose **Freeze plot** to keep that history
in place. With the plot focused, step through samples with the arrow keys.
Press Escape or choose **Resume plot** to catch up.

Freezing affects only the chart. The top readings, hold controls and
telemetry collection continue. A new run or fault returns the plot to
the latest history. Gaps separate runs and missing telemetry. The plot
uses 50 Hz reports and cannot show every 20 kHz current peak.

The page serves uPlot 1.6.32 locally from the npm release. The script
is the gzip-compressed distribution file. The stylesheet includes the
MIT license. Update both together.

## SERVO5 current supervision

SERVO6 and SERVO7 retain these checks. The 20 kHz control loop uses counters and
running sums. It stores no sample history. The following thresholds are bench engineering choices.
Neither simulation nor the disabled check verifies response under load.

- The q and d fields select **warnings** from 1 to 250 mA. Each has its
  own 200-cycle (10 ms) timer during drive and stopping. Absolute q error
  over tolerance sets bit 128. Absolute d over tolerance sets bit 256.
  Both thresholds stay unchanged during Stop. A warning remains visible
  until a new check or run. No warning renews the hold.
- **TRACK_D** trips after 10 ms continuously above 250 mA absolute d.
- **Q_EXCESS** trips after 10 ms continuously more than 250 mA outside
  the interval between zero and the signed q request. This catches
  unintended current, including current in the wrong direction.
- **Q_RESPONSE** tests consecutive non-overlapping 10 ms blocks with
  at least 250 mA requested in one direction. Mean q projected along
  that direction must reach 25% of mean requested magnitude. Falling
  below 250 mA or reversing cancels a partial block. Missing response
  below that demand can go undetected. The check cannot validate sensor
  calibration, available torque or external force.
- **Stop** ramps demand down at 400 A/s. The bridge shuts off as soon
  as 40 consecutive cycles have zero request and |d| + |q| below 150 mA.
  If that fails, the bridge still shuts off at 600 cycles (30 ms).
  The final 40 cycles must all have zero request and RMS magnitude
  sqrt(mean(d² + q²)) below 150 mA. Passing this fallback sets bit 512
  (late settling). Failing it latches **DECAY**. Currents use filtered,
  rounded mA. The final telemetry sample alone cannot establish RMS.
- Each stop checks the gate and phase control pins. A failed check
  latches **PIN**. The independent current, voltage, feedback, timing,
  speed and command supervision checks still apply.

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

**Download CSV** includes raw [protocol fields](../../../firmware/xdrive/protocol.md),
`set_` command parameters in wire units, UTC start, server `elapsed` seconds,
Stop timing and outcome. The first matching idle or fault ends the log.
Disconnected or incomplete logs lack a confirmed terminal report. A
50 Hz run log cannot reconstruct the final 40 control cycles of DECAY.

The server keeps the latest 50 runs and the last 30,000 reports per run
(about ten minutes) in `motor-control/runs.sqlite3`. Download important
runs before they expire. Partial history marks omissions or device gaps
over 30 ms. A bounded queue feeds a background writer. Overload and
storage errors show a warning and may lose entire runs. Abrupt shutdown
can lose queued reports and leave an incomplete log.

## Diagnosing a stop

The [SERVO4 protection audit](servo4-protections.md) covers all fault labels,
warning bits, fixed ramps, shutdown rules and host checks for that build.

Expand **Protections** for the controller thresholds, warnings and start
conditions. Edit **Run limits** while idle. The protection list is read only. A fault opens the matching group
and highlights the check. Limits based on a setting refer to the run
that tripped, even if the form now shows different values.

For DECAY, Q_RESPONSE, Q_EXCESS, TRACK_Q, TRACK_D and TRACK_DQ faults the page includes the first fault
report as the final point for the same run. The fault panel shows the
last filtered currents and their absolute sum, requested q, signed error,
bus and latest output speed estimate. From SERVO3 it also reports voltage
commands, saturation history and effective tracking thresholds. The off
marker confirms a firmware pin check at report time only. The
10 ms timers can expire between two 20 ms reports.
The final sample cannot show how long each axis was outside tolerance.
A reconnect to a latched trip recovers those readings without moving
the motor. Only the current connection supplies plot history. The trip
details remain visible after disconnect until a new session or reload.

### Optional 20 kHz capture

The SERVO4 recorder build announces itself on connection. Original SERVO4
still supplies the final readings but cannot recover past control cycles.
The recorder keeps up to 1,024 cycles (51.2 ms) in RAM, covering the
30 ms stop deadline plus at least 21.2 ms of preceding drive if available.
It exports after a clean controlled stop or a tracking or decay trip, only
with gate and phase inputs confirmed off. Rehearsal does not export a trace.
Earlier faults can prevent an export. No diagnostic packet renews a hold.

Wait for **20 kHz capture** before disconnecting. Reopening USB with DTR
reasserted can retrieve a retained trace until reset or another accepted
check or run. A reset loses the capture. The page shows the last matching
complete capture after checking run ID, packet order, CRC and terminal
readings. A bad download leaves ordinary telemetry and control independent.

Choose a signal group and scrub or step the slider one cycle at a time.
Zero on the x axis marks the first Stop cycle, or the trip for a drive
fault. Elapsed time counts completed cycles. Only the exact-zero flag
qualifies a zero request. The quiet count needs 40 consecutive cycles
below 150 mA combined. The 200-cycle tracking count carries into Stop.
Both tests use filtered current. The 4 A/s drive slew and 400 A/s stop
slew apply to q demand, not instantaneous measured current.

Download CSV before the next operation. It includes device ticks, relative
ms, mA currents and thresholds, mV PI outputs and requested limits, clipping
flags, raw shunt and bus ADC counts, raw rotor counts, filtered output rpm,
timer counts, warning mask and run metadata. Offset fields are thousandths
of an ADC count. Source 0 means a drive trip, 1 USB Stop, 2 duration.
The controller cannot identify the sender of a Stop or measure external
force. A delayed hold notice comes from the current server session.

### Supervision

The browser receives about 50 samples per second over one telemetry
stream. While Run is held, it echoes a new device timestamp about every
40 ms, starting with the first acknowledged offset or drive sample.
It can send the next echo while the previous HTTP reply is in flight.
Reading telemetry alone cannot keep the motor running. Reconnecting
never starts motion or clears a controller fault.

- **Hold signal delayed** means the server requested Stop. It rejects
  echoes more than 80 ms behind the newest report and accounts for
  serial delay. It also requests Stop when telemetry shows 160 ms
  without a renewed hold. Check for confirmation of gate-off.
- **TIMEOUT** is the controller's 200 ms command deadline, including
  offset measurement. **KEEP_STALE**, **KEEP_RUN** and **KEEP_ORDER**
  distinguish expired timestamps, the wrong run and repeated or older
  timestamps. The firmware accepts commands up to 120 ms old. Loss of
  USB DTR trips **USB**. A telemetry gap or clock reset is separate.
- Warnings persist until the next check or start and may coexist with a
  fault. One bad frame, magnetic warning or implausible encoder jump
  holds the last good angle for one 50 µs cycle. Two consecutive unusable
  samples while driving or stopping trip **FEEDBACK_LOST**. SPI hardware
  faults stop immediately. Motion during offset calibration cancels that
  start with a warning. The motor never restarts automatically.
- Reverse movement above 91 encoder counts and fewer than four forward
  counts in 500 ms are velocity warnings. A warning alone cannot establish
  that the output is moving correctly. Release Run and check the fixture.

## One servo command set

The following wire formats cover SERVO firmware. The [Rust protocol](../../../firmware/rust/rehearsal.md#usb-protocol) is separate.

The browser and USB clients use the same rehearsal, command,
limits, warnings and stop logic. Direct USB clients can optionally set
a duration for an earlier stop. The dashboard always runs while held.
Settings apply to one run and never write calibration. Speed and travel
refer to the estimated gearbox output. Current PI gains are shared by d
and q. On SERVO2–5 velocity PID and position P use rotor radians, seconds
and amps. SERVO6 and SERVO7 use output radians for mechanical control.

| Check | Command or trip |
| --- | --- |
| Velocity | ±60 output rpm, with 0.1–60 rpm/s target ramp from SERVO3 (default 5.968 rpm/s) |
| Position | SERVO3 and later targets must be inside the selected travel stop (0.1–360° from start, default 10°) |
| Speed | RAW_SPEED at 142 counts/ms, FILTERED_SPEED above 63 rpm, TORQUE_SPEED above the selected torque-mode limit |
| q current setting | 0.05–7 A |
| Phase current | PHASE_A, PHASE_B or PHASE_C at setting + 0.45 A, capped at 7 A |
| Filtered d or q | CURRENT_D or CURRENT_Q at setting + 0.25 A, capped at 7 A |
| Current magnitude | RAW_VECTOR or FILTERED_VECTOR at 7 A |
| Voltage per axis | SERVO3 and later accept separate q and d settings of 0.10–5.56 V before scaling |
| PWM | From SERVO3, SWING_A/B/C at 780/4200 of measured bus from midpoint, PWM_A/B/C outside 2100 ±780 timer counts |

SERVO3 replaces the fixed 3 V and 3.75 V checks with limits derived
from the centered PWM sampling window. The worst terminal deviation is
√3/2 times the d/q vector length. Reserve one compare count for rounding.
The available vector is `bus × 779/4200 × 2/√3`, about 5.14 V at 24 V.
If the pair of voltage settings exceeds that length, the controller scales
both PI limits proportionally every cycle, including their integrators.
The page previews this from the latest bus report. The drive and tracking
fault reports show PI voltages. A saturation warning means at least one
limit was reached during the run. It does not establish why a fault occurred.

SERVO2 keeps a shared 0.10–3 V setting, 3.75 V phase deviation trip,
±6° position command, about 10° travel stop, fixed 5 rotor rad/s² ramp
and fixed 160/180 mA tracking thresholds. The server rejects a packet
with settings that do not match the connected version.

60 rpm is a request ceiling. Available voltage, back EMF and load can
limit actual speed. The software tests use simulated feedback.

The controller requires a stationary shaft within 16 encoder counts for one
second, valid encoder feedback and a successful rehearsal. A jump above
12 counts per 50 µs is discarded. After one discarded sample the next
angle may span 24 counts. Offset calibration verifies
80× gain and 2048 samples for mean and spread. The firmware checks bus
ADC counts 1372–1698 (about 21–26 V). The page requires 23–25 V to start.

Current control runs at 20 kHz, motion control at 1 kHz.
On SERVO2 through SERVO4, tracking trips
after 200 consecutive cycles (10 ms) with absolute q error or d current
above its tolerance. The SERVO3 range is 1–250 mA per axis. Defaults
are 160 mA q and 180 mA d, also the maximum tolerances during stopping.
Increasing a tolerance can hide a tracking failure below that threshold.
A tolerance above a small q target can allow zero response without a trip.
Both axes share the timer. The code identifies the axes outside
tolerance on the final cycle only.
On those earlier builds a normal stop ramps q to zero and requires 2 ms
with absolute d plus absolute q below 150 mA within 30 ms. The firmware
checks ADC phase, PWM timing and gate state. It trips on calculations
later than 43 µs or total work reaching 46 µs in a 50 µs cycle.
An independent hardware watchdog covers a stalled control interrupt.

The DRV8301 uses latched overcurrent protection with a 60 mV MOSFET
voltage threshold. The corresponding current depends on the MOSFETs and
temperature. SimpleFOC limits the q current request. PWM can circulate
substantial winding current at low supply current, and braking can return
energy to the bus. The supply limit alone cannot protect the motor or
bridge. These checks do not measure winding temperature.
