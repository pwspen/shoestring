# Supervised XDrive bench control

Open `/motor` from the same robot site as the other tools, using a browser
at the bench. The server owns the paired USB port. The browser sends
commands to the same site and needs no USB access. Close the angle page
and other serial tools first. The [local updater](../xdrive.md) handles
installation separately. Only the paired XDrive running the Rust bench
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
snapshots at about 50 Hz. **Check** exercises the actual PWM pins with
the gate low. **Hold to run** raises the gate, calibrates and starts
driving automatically if the checks pass. Review saved settings first.
Release stops the drive. A fault requires inspection and a hardware reset.

## Control settings

The current PI runs at 20 kHz in every mode. Current P accepts 0.01 to 100
and Current I accepts 0 to 10,000. The defaults remain 0.55 and 1,150.
High gains can cause oscillation and voltage saturation. Check exercises
fixed gains with synthetic inputs and cannot validate a tuning choice.

The mechanical controller runs at 1 kHz. For velocity or position, enter
the estimated output acceleration per amp in rad/s²/A for this connection.
It is cleared on disconnect and never used as a shared default. The
observer bandwidth is fixed at 10 Hz.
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
keeps its destination. Normal q current changes are limited to 4 A/s.
Crossing the moving velocity reference alone leaves that limit in place.

**Speed limit** can indicate a projected overshoot of the final velocity
target or the absolute speed guard. These can reduce accelerating current
toward zero at up to 400 A/s. Speed can still exceed the target after a
stall. See the [release simulations](../../../firmware/rust/rehearsal.md#native-validation)
before choosing limits. Never release a restraint while driving.

After power-up settling, the controller requires 20 consecutive valid
encoder frames within 100 ms before beginning the stationary check.
After that first acquisition a single invalid frame trips the controller.

## Shared settings

The page loads shared defaults from the server on open. Valid edits save
automatically after a short pause. **Saved** confirms the server wrote
`motor-control/config.json` in the project root. Reload other browsers to
pick up changes. The latest successful save replaces the whole form.
Each mode remembers its target. Torque and position share **Speed limit**
(`mrpm`). Velocity remembers a separate limit (`velocity_mrpm`), initially
60 rpm for older files. In torque mode this is a trip. In the other modes
it limits accelerating current and cannot prevent overshoot. The velocity
target cannot exceed its speed limit. The optional timer saves as `ms`,
with zero or a missing field meaning hold only.
Lowering a limit past an inactive target
resets that target to zero. Percentage inputs save the corresponding
physical values. The file uses USB integer units plus the optional idle
draw in mA. It cannot start, resume or change a running command.

Space on Run or the page holds motion until release. While waiting for
readiness another press is consumed without scrolling or queuing motion.
Use a fresh press once ready. Other controls keep their keyboard behavior.

## Running the unloaded fixture

Use only the original GIM8108-8 with the unchanged phase order, J4 wiring
and MT6701 mounting from the alignment test. Leave J4 pin 5 free. Bolt
the motor down with nothing on the shaft. Use a fused, current-limited
24 V supply and a separate, reachable cutoff. Keep clear. Use the cutoff
for unexpected movement, heating, sound or loss of supervision.

1. Connect and keep the shaft still. Run the gate-off check. It exercises
   the PWM logic and current controller with synthetic feedback for half a second.
   Check the timing margin. The check cannot verify the power MOSFETs.
2. Select torque, velocity or position and set the signed target while stopped.
   Torque uses q current in mA. Velocity uses output rpm. Position uses
   output degrees relative to the start of this run. The rotor encoder
   and nominal 8:1 ratio give an estimate, subject to gearbox backlash.
   Leave **Drive time** blank for hold only. A set time (100–3,600,000 ms)
   starts after calibration and requests Stop on expiry. Keep holding to
   run. Release always requests Stop, including before the timer expires.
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
available slider range. Each row shows its bounds. The
current and voltage sliders also show the percentage there. Voltage
sliders become available with live bus telemetry. The signed target
slider spans the active mode's limits and shows percent of rated current
in torque mode.

The active command, limits and gains share a pane. Telemetry scrolls
independently. On very short screens the settings can scroll above
the fixed Check, Hold to run and Stop buttons. **Limits** shows the combined
voltage budget and effective values when scaled. **Fixed** opens the
independent protection thresholds. Changing warning levels cannot move
a fault threshold.

Both the signed torque target and the current limit use 7 A as 100%,
matching the motor's rated current and
the controller's q command ceiling. The target must fit inside the
selected current limit. The 350 W, 24 V supply provides about 14.6 A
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
Position, speed, tolerance lines, live numbers, power estimates and the
final trip sample stay unaveraged. This affects display only.

Output motion uses degrees. One output rpm is 6°/s. A estimates the
change in velocity over successive 50 Hz reports using the controller
clock. It is noisy at low speed and unavailable across gaps, run changes
and fault boundaries. A err estimates commanded acceleration minus A
in velocity mode, using the ramp reported by the controller. The estimated
disturbance torque assumes 1 N·m/A and includes friction and model error.
The DC estimate uses the sampled d/q voltage and current. Enter measured
idle draw to include it. Use a supply meter to verify actual power.

## Supervision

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

**Download CSV** includes raw [protocol fields](../../../firmware/rust/rehearsal.md#usb-protocol),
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
